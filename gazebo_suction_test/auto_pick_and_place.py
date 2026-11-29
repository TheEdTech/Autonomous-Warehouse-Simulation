#!/usr/bin/env python3
"""One-command, feedback-checked pickup trial for this specific test robot."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from tf2_msgs.msg import TFMessage

ARM = ['arm_yaw_joint', 'shoulder_joint', 'elbow_joint', 'wrist_pitch_joint', 'wrist_roll_joint']
LIMITS = [(-2.967060, 2.967060), (-1.396263, 1.396263), (-2.007129, 2.007129),
          (-1.745329, 1.745329), (-3.141593, 3.141593)]


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_command(pose, target):
    """Track a clear straight lane while correcting measured sideways drift."""
    x,y,yaw=pose
    tx,ty,heading=target
    dx,dy=tx-x,ty-y
    along=dx*math.cos(heading)+dy*math.sin(heading)
    cross=-dx*math.sin(heading)+dy*math.cos(heading)
    if abs(along)<.006:
        return 0.0,0.0,abs(cross)<.020 and abs(wrap(heading-yaw))<.10
    direction=1 if along>0 else -1
    # Gentle correction and a longer lookahead avoid aggressive left/right
    # reversals when simulator/ROS feedback has finite latency.
    desired=heading+direction*clamp(math.atan2(cross,.45),-.35,.35)
    error=wrap(desired-yaw)
    return (clamp(.45*along,-.06,.06)*max(0.0,math.cos(error)),
            clamp(.5*error,-.12,.12),False)


def platform_supports_box(position, quaternion):
    """Check the rotated 400 mm box footprint and bottom against the green support."""
    x,y,z=position
    qx,qy,qz,qw=quaternion
    rows=[(1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)),
          (2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)),
          (2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy))]
    hx,hy,hz=[.2*sum(abs(v) for v in row) for row in rows]
    return (abs(x-1.1)+hx <= .347 and abs(y-1.2)+hy <= .347
            and .14 <= z-hz <= .18)


def solve_arm(radius, tip_height, reference, base_height=0.0):
    """Analytical IK for the exported two-link pitch chain, cup facing down.

    The 350 mm shoulder height and link vectors come from the checked URDF.
    This solver is intentionally specific to this robot, not general MoveIt IK.
    """
    upper = math.hypot(-0.10, 0.27)
    fore = math.hypot(0.30, 0.08)
    alpha = math.atan2(0.27, -0.10)
    beta = math.atan2(0.08, 0.30)
    vertical = tip_height + 0.077 + 0.0975 - (0.35 + base_height)
    cosine = (radius**2 + vertical**2 - upper**2 - fore**2) / (2 * upper * fore)
    if abs(cosine) > 1:
        raise RuntimeError('Requested cup position is outside arm reach.')
    candidates = []
    for theta in (math.acos(clamp(cosine, -1, 1)), -math.acos(clamp(cosine, -1, 1))):
        shoulder = alpha - math.atan2(vertical, radius) + math.atan2(
            fore * math.sin(theta), upper + fore * math.cos(theta))
        elbow = beta - alpha - theta
        wrist = -shoulder - elbow
        q = [0.0, shoulder, elbow, wrist, 0.0]
        if all(low <= value <= high for value, (low, high) in zip(q, LIMITS)):
            candidates.append(q)
    if not candidates:
        raise RuntimeError('Cup position has no solution within the exported joint limits.')
    return min(candidates, key=lambda q: sum((a-b)**2 for a, b in zip(q, reference)))


def make_world(source, destination):
    world = ET.parse(source)
    box = world.find("world/model[@name='test_box']")
    # Move the box toward the front of its support so this short arm can reach
    # it without driving the chassis into the platform. The 400 mm box remains
    # fully supported: its front edge is x=.76, the platform edge is x=.75.
    box.find('pose').text = '0.96 0 0.35 0 0 0'
    publisher = ET.SubElement(box, 'plugin', filename='gz-sim-pose-publisher-system',
                              name='gz::sim::systems::PosePublisher')
    for key, value in {'publish_model_pose': 'true', 'publish_link_pose': 'false',
                       'publish_nested_model_pose': 'false', 'publish_visual_pose': 'false',
                       'publish_collision_pose': 'false', 'publish_sensor_pose': 'false',
                       'use_pose_vector_msg': 'true', 'static_publisher': 'false',
                       'update_frequency': '20', 'topic': '/test_box/pose'}.items():
        ET.SubElement(publisher, key).text = value
    world.write(destination, encoding='utf-8', xml_declaration=True)


class Trial(Node):
    def __init__(self):
        super().__init__('automatic_pickup_trial')
        self.joints = {}
        self.odom = None
        self.base_pose = None
        self.box_rotation = None
        self.last_base_pose = 0.0
        self.last_box_pose = 0.0
        self.trace = []
        self.stage = 'starting'
        self.progress_path = None
        self.last_progress = 0.0
        self.box = None
        self.attached = None
        self.debug = 'No suction diagnostics received.'
        self.desired = None
        self.bias = [0.0]*5
        self.require_grip = False
        self.last_feedback = 0.0
        self.last_control = time.monotonic()
        sensor_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        self.vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.grip = self.create_publisher(Bool, '/suction/enable', 10)
        self.arm = [self.create_publisher(Float64, '/arm/'+name+'/cmd_pos', 10) for name in ARM]
        self.create_subscription(JointState, '/joint_states', self.on_joints, sensor_qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, sensor_qos)
        self.create_subscription(Bool, '/suction/attached', self.on_grip, 10)
        self.create_subscription(String, '/suction/debug', self.on_debug, 10)
        self.create_subscription(TFMessage, '/test_box/pose', self.on_box, sensor_qos)
        self.create_subscription(TFMessage, '/test_robot/pose', self.on_base, sensor_qos)

    def on_joints(self, msg):
        self.joints.update({n: p for n, p in zip(msg.name, msg.position) if n in ARM})
        self.last_feedback = time.monotonic()

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.odom = (p.x, p.y, yaw)

    def on_grip(self, msg):
        self.attached = msg.data

    def on_debug(self, msg):
        self.debug = msg.data

    def on_box(self, msg):
        if msg.transforms:
            p = msg.transforms[0].transform.translation
            q = msg.transforms[0].transform.rotation
            self.box = (p.x, p.y, p.z)
            self.box_rotation = (q.x,q.y,q.z,q.w)
            self.last_box_pose = time.monotonic()

    def on_base(self, msg):
        if msg.transforms:
            t=msg.transforms[0].transform
            p,q=t.translation,t.rotation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.base_pose=(p.x,p.y,yaw)
            self.last_base_pose=time.monotonic()

    def tick(self, duration=0.05):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            now = time.monotonic()
            if self.progress_path and now-self.last_progress>2:
                self.progress_path.write_text(json.dumps({'state':'RUNNING','stage':self.stage,
                    'measured_base':self.base_pose,'wheel_odom':self.odom,'box':self.box,
                    'attached':self.attached,'suction_debug':self.debug},indent=2),encoding='utf-8')
                self.last_progress=now
            if self.desired is not None and (now-self.last_base_pose>1.0 or now-self.last_box_pose>1.0
                                             or now-self.last_feedback>1.0):
                # Stop driving immediately, then allow a transient DDS/simulator
                # interruption to recover. Never continue on old poses.
                self.velocity()
                print('  Feedback delayed: holding position while waiting for fresh data.',flush=True)
                recovery_deadline=now+8
                while (time.monotonic()-self.last_base_pose>1.0 or
                       time.monotonic()-self.last_box_pose>1.0 or
                       time.monotonic()-self.last_feedback>1.0):
                    if time.monotonic()>recovery_deadline:
                        raise RuntimeError('Robot/box/joint feedback did not recover within 8 seconds; holding the load.')
                    rclpy.spin_once(self,timeout_sec=.05)
                    self.velocity()
                now=time.monotonic()
            if self.desired is not None and len(self.joints) == 5 and now-self.last_control>=.05:
                if now-self.last_feedback > 2:
                    raise RuntimeError('Joint feedback stopped. Is physics still playing?')
                dt = clamp(now-self.last_control, 0, 0.05)
                for i, (name, pub) in enumerate(zip(ARM, self.arm)):
                    error = self.desired[i]-self.joints[name]
                    # A bounded, slow outer correction compensates gravity error
                    # in the existing PID. Avoid winding up during larger moves.
                    if abs(error) < 0.08:
                        self.bias[i] = clamp(self.bias[i]+error*0.6*dt, -0.15, 0.15)
                    pub.publish(Float64(data=clamp(self.desired[i]+self.bias[i], *LIMITS[i])))
                self.last_control = now
            if self.require_grip and self.attached is False:
                raise RuntimeError('Attachment status became false during transport.')

    def velocity(self, linear=0.0, angular=0.0):
        msg = Twist(); msg.linear.x = linear; msg.angular.z = angular
        self.vel.publish(msg)

    def wait_ready(self):
        deadline = time.monotonic()+45
        while time.monotonic() < deadline:
            self.tick(0.1)
            if len(self.joints)==5 and self.base_pose is not None and self.box is not None and self.attached is not None:
                self.desired = [self.joints[j] for j in ARM]
                return
        raise RuntimeError('Missing startup feedback: joints=%s measured_base_pose=%s box_pose=%s suction_status=%s. '
                           'Check gazebo_trial.log for plugin or bridge errors.' %
                           (len(self.joints), self.base_pose is not None, self.box is not None, self.attached))

    def move_arm(self, goal, seconds=3.0):
        start = list(self.desired)
        began = time.monotonic()
        while time.monotonic()-began < seconds:
            t = clamp((time.monotonic()-began)/seconds, 0, 1)
            t = t*t*(3-2*t)
            self.desired = [a+(b-a)*t for a,b in zip(start,goal)]
            self.tick()
        self.desired = list(goal)

    def cup_path(self, start, end, seconds=4.0):
        for i in range(1, 13):
            t=i/12
            target=solve_arm(start[0]+(end[0]-start[0])*t,
                             start[1]+(end[1]-start[1])*t, self.desired)
            self.move_arm(target, seconds/12)
        self.tick(2.0)

    def translate(self, x, y, heading, allow_extension=False):
        deadline = time.monotonic()+120
        settled_since=None
        original=(x,y,heading)
        target=original
        extension_count=0
        returning=False
        last_print=0.0
        while time.monotonic()<deadline:
            linear,angular,arrived=pose_command(self.base_pose,target)
            px,py,yaw=self.base_pose
            dx,dy=target[0]-px,target[1]-py
            along=dx*math.cos(heading)+dy*math.sin(heading)
            cross=-dx*math.sin(heading)+dy*math.cos(heading)
            # At a lane endpoint the low-level controller deliberately stops.
            # If lateral/heading error remains, zero speed cannot correct it.
            # In the designated clear area only, extend the lane, straighten,
            # then reverse along it to the original waypoint. Never extend a
            # final approach into a pickup/drop-off platform.
            if abs(along)<.006 and not arrived:
                if not allow_extension or extension_count>=3:
                    self.velocity()
                    raise RuntimeError('Lane endpoint needs alignment correction; holding the box. '
                                       'Cross error='+str(round(cross,4))+' m, heading error='
                                       +str(round(wrap(heading-yaw),4))+' rad.')
                direction=1 if along>=0 else -1
                target=(target[0]+direction*.60*math.cos(heading),
                        target[1]+direction*.60*math.sin(heading),heading)
                extension_count+=1;returning=True;settled_since=None
                deadline=max(deadline,time.monotonic()+120)
                self.trace.append({'action':'clear_lane_alignment','target':target,'measured_base':self.base_pose})
                print('  Correcting lane alignment in clear space, then returning to the waypoint.',flush=True)
                continue
            if arrived:
                self.velocity()
                if settled_since is None:settled_since=time.monotonic()
                if time.monotonic()-settled_since>=.5:
                    if returning:
                        target=original;returning=False;settled_since=None
                        deadline=max(deadline,time.monotonic()+120)
                        continue
                    self.trace.append({'action':'translate','target':[x,y,heading],
                                       'measured_base':self.base_pose,'wheel_odom':self.odom,'box':self.box})
                    return
            else:
                settled_since=None
                self.velocity(linear,angular)
            if time.monotonic()-last_print>5:
                print('  Driving: measured=(%.3f, %.3f), waypoint=(%.3f, %.3f), cross error=%.3f m'
                      %(px,py,target[0],target[1],cross),flush=True)
                last_print=time.monotonic()
            self.tick()
        self.velocity();raise RuntimeError('Base did not reach the planned position.')

    def turn(self, heading):
        deadline=time.monotonic()+60
        while time.monotonic()<deadline:
            error=wrap(heading-self.base_pose[2])
            if abs(error)<.008:
                self.velocity();self.tick(.5);return
            self.velocity(0.0,clamp(error*.8,-.3,.3));self.tick()
        self.velocity();raise RuntimeError('Base did not reach the planned heading.')

    def suction(self, enabled):
        deadline=time.monotonic()+8
        while time.monotonic()<deadline:
            self.grip.publish(Bool(data=enabled));self.tick(.1)
            if self.attached is enabled:
                return
        raise RuntimeError('Suction did not become '+str(enabled)+'. '+self.debug)


def run_trial(node):
    report={}
    def stage(text):
        node.stage=text
        print('\nTEST: '+text,flush=True)
        node.trace.append({'stage':text,'measured_base':node.base_pose,'wheel_odom':node.odom,'box':node.box})
    stage('Waiting for robot, box position and suction status')
    node.wait_ready();node.velocity();node.suction(False)
    report['initial_box_xyz']=node.box
    if math.dist(node.box,(.96,0,.35))>.04:
        raise RuntimeError('The starting box is not in the expected fresh-scene position.')
    stage('Driving to the pickup approach')
    node.translate(.410,0,0)
    stage('Raising the empty arm into a reachable approach pose')
    carry=(.30,.65);contact=(.455,.556)
    node.move_arm(solve_arm(*carry,node.desired),4);node.tick(2)
    stage('Extending and lowering the cup toward the brown box')
    node.cup_path(carry,contact,5)
    stage('Enabling suction; lifting is blocked until attached=True')
    node.suction(True);node.require_grip=True
    stage('Lifting and retracting the box')
    node.cup_path(contact,carry,5);node.tick(1)
    report['lifted_box_xyz']=node.box
    if node.box[2]<report['initial_box_xyz'][2]+.06:
        raise RuntimeError('Attachment reported true, but measured box height did not rise by 6 cm.')
    stage('Carrying the box along the clear route')
    node.translate(.15,0,0,allow_extension=True);node.turn(math.pi/2)
    node.translate(.15,1.2,math.pi/2,allow_extension=True);node.turn(0)
    stage('Correcting turn drift in the clear area before the drop-off approach')
    # A long, clear backing lane lets skid-steer lateral error decay before
    # the final straight approach; avoid another in-place turn at the support.
    node.translate(-.60,1.2,0,allow_extension=True)
    node.translate(.410,1.2,0)
    stage('Lowering the box onto the green platform')
    node.cup_path(carry,contact,5)
    if not platform_supports_box(node.box,node.box_rotation):
        raise RuntimeError('Release blocked: the measured box footprint/bottom is not safely over '
                           'the green platform. Box='+str(node.box)+' base='+str(node.base_pose))
    node.require_grip=False;node.suction(False);node.tick(1)
    stage('Retracting the cup and checking box placement')
    node.cup_path(contact,carry,5);node.tick(1)
    report['placed_box_xyz']=node.box
    x,y,z=node.box
    if abs(x-.96)>.06 or abs(y-1.2)>.06 or abs(z-.35)>.035:
        raise RuntimeError('Released box is not settled at the expected green-platform location: '+str(node.box))
    report['result']='PASS: measured lift, transport and released placement'
    report['trace']=node.trace
    node.velocity()
    return report


def inspect_scene(node,process,paused=True):
    """Keep the existing GUI alive, without rerunning or releasing the load."""
    if process is None or process.poll() is not None:return
    if node and rclpy.ok():node.velocity()
    if node and node.progress_path:
        node.progress_path.write_text(json.dumps({'state':'PAUSED_FOR_INSPECTION','stage':node.stage,
            'measured_base':node.base_pose,'box':node.box,'attached':node.attached},indent=2),encoding='utf-8')
    if paused:
        subprocess.run(['gz','service','-s','/world/box_test/control',
            '--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean',
            '--timeout','2000','--req','pause: true'],capture_output=True,text=True)
    print('\nGazebo remains OPEN for inspection (pause requested). '
          'Close its window or press Ctrl+C in THIS terminal when finished.',flush=True)
    try:
        while process.poll() is None:
            if node and rclpy.ok():
                # Do not use tick here: pausing stops feedback, and a test
                # timeout must never close the GUI during inspection.
                rclpy.spin_once(node,timeout_sec=.1)
                node.velocity()
            else:time.sleep(.1)
    except KeyboardInterrupt:
        pass


def configure_local_dds(directory):
    """Per-run CycloneDDS configuration; never edits the user's ROS settings."""
    config=directory/'cyclonedds_local.xml'
    config.write_text('''<?xml version="1.0"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces><NetworkInterface name="lo"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>50</MaxAutoParticipantIndex>
      <Peers><Peer Address="127.0.0.1"/></Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
''',encoding='utf-8')
    os.environ['CYCLONEDDS_URI']=config.as_uri()
    return config


def main():
    root=Path(__file__).resolve().parent
    logs=root/'test_logs';logs.mkdir(exist_ok=True)
    print('Building the updated suction plugin...',flush=True)
    try:
        with (logs/'build.log').open('w',encoding='utf-8') as build_log:
            subprocess.run(['cmake','-S',str(root),'-B',str(root/'build')],check=True,
                           stdout=build_log,stderr=subprocess.STDOUT)
            subprocess.run(['cmake','--build',str(root/'build'),'-j2'],check=True,
                           stdout=build_log,stderr=subprocess.STDOUT)
        print('Plugin build OK. Full build log: '+str(logs/'build.log'),flush=True)
    except subprocess.CalledProcessError:
        print('\n'+'\n'.join((logs/'build.log').read_text(errors='replace').splitlines()[-30:]))
        print('\nTEST STOPPED: suction plugin build failed. The compiler error above is the cause; '
              'Gazebo and the pickup sequence have not started.',file=sys.stderr,flush=True)
        return 1
    temp=Path(tempfile.mkdtemp(prefix='warehouse_pickup_trial_'))
    world=temp/'automatic_test.sdf';make_world(root/'empty_box_test.sdf',world)
    # Only this trial's processes use these temporary communication settings.
    os.environ['ROS_DOMAIN_ID']=str(60+os.getpid()%40)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    os.environ['GZ_PARTITION']='warehouse_pickup_trial_'+str(os.getpid())
    configure_local_dds(temp)
    log_path=logs/'gazebo_trial.log'
    process=None;node=None
    try:
        with log_path.open('w',encoding='utf-8') as log:
            process=subprocess.Popen(['ros2','launch',str(root/'gazebo_suction_test.launch.py'),
                                      'world:='+str(world)],stdout=log,stderr=subprocess.STDOUT,
                                     start_new_session=True)
            print('Starting a fresh Gazebo test. Runtime log: '+str(log_path),flush=True)
            # Resume physics via the new world's own transport partition.
            for attempt in range(15):
                if process.poll() is not None:raise RuntimeError('Gazebo launch exited early; see its log.')
                result=subprocess.run(['gz','service','-s','/world/box_test/control',
                    '--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean',
                    '--timeout','2000','--req','pause: false'],capture_output=True,text=True)
                if result.returncode==0 and 'true' in result.stdout.lower():break
                time.sleep(.5)
            else:raise RuntimeError('Could not start physics in the fresh world; see gazebo_trial.log.')
            rclpy.init();node=Trial();node.progress_path=logs/'live_progress.json'
            report=run_trial(node)
            (logs/'trial_result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
            print('\n'+report['result'],flush=True)
            inspect_scene(node,process)
    except KeyboardInterrupt:
        print('\nTrial stopped by user.')
    except Exception as error:
        (logs/'trial_result.json').write_text(json.dumps({'result':'FAILED','reason':str(error),
            'suction_debug':node.debug if node else None,'box_xyz':node.box if node else None,
            'measured_base':node.base_pose if node else None,'wheel_odom':node.odom if node else None,
            'trace':node.trace if node else []},indent=2),encoding='utf-8')
        print('\nTEST STOPPED: '+str(error)+'\nLog: '+str(log_path),file=sys.stderr,flush=True)
        if node:node.velocity()
        if log_path.exists():print('\nLast launch log lines:\n'+'\n'.join(log_path.read_text(errors='replace').splitlines()[-30:]))
        inspect_scene(node,process)
        return 1
    finally:
        if node:
            if rclpy.ok():
                node.velocity()
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        if process and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM)
    return 0


if __name__=='__main__':
    sys.exit(main())
