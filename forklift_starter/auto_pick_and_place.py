#!/usr/bin/env python3
"""One-command physical pallet test for the included forklift scene.

Uses persistent ROS publishers and ros_gz_bridge, measured model poses and joint
feedback. Never attaches, teleports or changes the mass of the load.
"""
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

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from tf2_msgs.msg import TFMessage
except ImportError as exc:
    raise SystemExit('ROS Python modules unavailable. Run: source /opt/ros/jazzy/setup.bash\n'+str(exc))

SHELF_HEIGHT = 1.20
APPROACH_LIFT = SHELF_HEIGHT + .10
WITHDRAW_LIFT = SHELF_HEIGHT + .005
TRAVEL_SPEED = .25
EMPTY_APPROACH_SPEED = 6.0 / 3.6
EMPTY_SPEED = 8.0 / 3.6
PICKUP_SPEED = .18
PRECISE_SPEED = .10
WITHDRAW_SPEED = .12
TURN_SPEED = .35
PICKUP_X = 1.30
LANE_Y = 2.50
START_X = -8.0
PICKUP_BASE_X = .11
SLOW_APPROACH_X = PICKUP_BASE_X - .80
EMPTY_LIFT_RATE = .18
EMPTY_LOWER_RATE = .25
LOADED_LIFT_RATE = .06
LOADED_LOWER_RATE = .05


def clamp(v,lo,hi):return max(lo,min(hi,v))
def lift_ramp(current,target,dt,up_rate,down_rate):
    rate=up_rate if target>=current else down_rate
    step=rate*clamp(dt,0.,.10)
    return current+clamp(target-current,-step,step)
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def yaw(q):
    x,y,z,w=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def rotation(q):
    x,y,z,w=q
    return ((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),
         (2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)),
         (2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)))

def half_extents(q,size):
    rot=rotation(q)
    return tuple(sum(abs(a)*b/2 for a,b in zip(row,size)) for row in rot)

def box_on_pallet(pallet,box):
    px,py,pz,pq=pallet;bx,by,bz,bq=box
    pr,br=rotation(pq),rotation(bq);d=(bx-px,by-py,bz-pz)
    local=[sum(pr[j][i]*d[j] for j in range(3)) for i in range(3)]
    ext=[.2*sum(abs(sum(pr[k][i]*br[k][j] for k in range(3))) for j in range(3)) for i in range(3)]
    return abs(local[0])+ext[0]<.39 and abs(local[1])+ext[1]<.29 and abs((local[2]-ext[2])-.07)<.025

def centered_pose(name,position,q):
    # Pallet model origin is its bottom centre; all checks use the geometric centre.
    if name=='pallet':
        r=rotation(q)
        position=tuple(v+.07*r[i][2] for i,v in enumerate(position))
    return (*position,q)

def supported(pallet,box,shelf_height=SHELF_HEIGHT):
    """Whole pallet is on the selected shelf; box is on pallet."""
    px,py,pz,pq=pallet;bx,by,bz,bq=box
    hx,hy,hz=half_extents(pq,(.8,.6,.14))
    return (abs(px-2.4)+hx<=.465 and abs(py-2.5)+hy<=.51
            and abs((pz-hz)-shelf_height)<.015
            and box_on_pallet(pallet,box))

def lane_command(pose,x,y,heading,speed=TRAVEL_SPEED,cross_tolerance=.025):
    dx,dy=x-pose[0],y-pose[1]
    along=dx*math.cos(heading)+dy*math.sin(heading)
    cross=-dx*math.sin(heading)+dy*math.cos(heading)
    if abs(along)<.009:
        error=wrap(heading-pose[2])
        return 0.,clamp(.65*error,-.08,.08),abs(cross)<cross_tolerance and abs(error)<.015
    direction=1 if along>0 else -1
    desired=heading+direction*clamp(math.atan2(cross,.65),-.15,.15)
    error=wrap(desired-pose[2])
    # Gentler distance gain at cruising speed leaves room for measured braking.
    gain=.40 if speed>.5 else .60
    v=clamp(gain*along,-speed,speed)*max(0.,math.cos(error))
    return v,clamp(.65*error,-.10,.10),False

def point_command(pose,x,y,direction):
    """Turn toward a nearby point, then drive to it. No sideways velocity."""
    dx,dy=x-pose[0],y-pose[1];distance=math.hypot(dx,dy)
    if distance<.008:return 0.,0.,True
    bearing=math.atan2(dy,dx)+(math.pi if direction<0 else 0.)
    error=wrap(bearing-pose[2])
    angular=clamp(.8*error,-.18,.18)
    # Rotate before translating to avoid cutting a loaded arc into a shelf.
    linear=0. if abs(error)>.20 else direction*min(.06,.7*distance)*max(0.,math.cos(error))
    return linear,angular,False

def prepare_world(source,destination,straight_test=False):
    tree=ET.parse(source);world=tree.find('world')
    if world is None or world.get('name')!='forklift_test':raise RuntimeError('Unexpected world; use the included forklift_test.sdf.')
    if straight_test:
        # A dedicated placement test: all motion is along X. The pickup is clear
        # of the rack so the loaded pallet can be raised without crossing a shelf.
        for name,position in {'warehouse_forklift':f'{START_X} {LANE_Y} 0 0 0 0',
                              'pallet':f'{PICKUP_X} {LANE_Y} .002 0 0 0',
                              'test_box':f'{PICKUP_X} {LANE_Y} .343 0 0 0'}.items():
            model=world.find(f"model[@name='{name}']")
            pose=model.find('pose')
            if pose is None:pose=ET.SubElement(model,'pose')
            pose.text=position
        # Room to accelerate and brake at 6-8 km/h in this dedicated test lane.
        floor=world.find("model[@name='floor']/link")
        for size in floor.findall('./visual/geometry/box/size')+floor.findall('./collision/geometry/box/size'):
            size.text='24 12 .10'
    for name in ['warehouse_forklift','pallet','test_box']:
        model=world.find(f"model[@name='{name}']")
        if model is None:raise RuntimeError('World is missing '+name)
        p=ET.SubElement(model,'plugin',filename='gz-sim-pose-publisher-system',name='gz::sim::systems::PosePublisher')
        params={'publish_model_pose':'true','publish_link_pose':'false','publish_nested_model_pose':'false',
                'publish_visual_pose':'false','publish_collision_pose':'false','publish_sensor_pose':'false',
                'use_pose_vector_msg':'true','static_publisher':'false','update_frequency':'30',
                'topic':'/trial/'+name+'/pose'}
        for key,value in params.items():ET.SubElement(p,key).text=value
    ET.indent(tree,space='  ');tree.write(destination,encoding='utf-8',xml_declaration=True)

def configure_dds(directory):
    config=directory/'local_dds.xml'
    config.write_text('''<CycloneDDS xmlns="https://cdds.io/config"><Domain Id="any">
<General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General>
<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery>
</Domain></CycloneDDS>''')
    os.environ['CYCLONEDDS_URI']=config.as_uri()


class Trial(Node):
    def __init__(self,logs,processes):
        super().__init__('forklift_automatic_trial')
        self.logs=logs;self.processes=processes
        self.stage='Waiting for feedback';self.poses={};self.stamps={};self.lift=None;self.lift_stamp=0.
        self.goal=0.;self.sent_lift=0.;self.motion=(0.,0.);self.carry_offset=None
        self.require_load=False;self.last_progress=0.;self.last_send=0.
        self.measured_speed=None;self.previous_base_sample=None;self.peak_speed=0.
        self.sim_time=None;self.lift_ramp_stamp=None
        self.lift_rates=(EMPTY_LIFT_RATE,EMPTY_LOWER_RATE)
        self.vel=self.create_publisher(Twist,'/forklift/cmd_vel',10)
        self.lifter=self.create_publisher(Float64,'/forklift/lift_cmd',10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(JointState,'/forklift/joint_states',self.on_joints,qos)
        for name in ['warehouse_forklift','pallet','test_box']:
            self.create_subscription(TFMessage,'/trial/'+name+'/pose',lambda msg,n=name:self.on_pose(n,msg),qos)

    def on_joints(self,msg):
        for name,value in zip(msg.name,msg.position):
            if name.split('::')[-1]=='fork_carriage_joint':self.lift=value;self.lift_stamp=time.monotonic()

    def on_pose(self,name,msg):
        transforms=[t for t in msg.transforms if t.child_frame_id.split('::')[-1]==name]
        if not transforms and len(msg.transforms)==1:transforms=msg.transforms
        if not transforms:return
        t=transforms[0].transform;p,q=t.translation,t.rotation
        self.poses[name]=centered_pose(name,(p.x,p.y,p.z),(q.x,q.y,q.z,q.w));self.stamps[name]=time.monotonic()
        if name=='warehouse_forklift':
            stamp=transforms[0].header.stamp
            sim_time=stamp.sec+stamp.nanosec*1e-9
            self.sim_time=sim_time
            if self.previous_base_sample:
                old_time,old_x,old_y=self.previous_base_sample;dt=sim_time-old_time
                if .005<dt<.5:
                    speed=math.hypot(p.x-old_x,p.y-old_y)/dt
                    self.measured_speed=speed if self.measured_speed is None else .75*self.measured_speed+.25*speed
                    self.peak_speed=max(self.peak_speed,self.measured_speed)
            self.previous_base_sample=(sim_time,p.x,p.y)

    def base(self):
        x,y,z,q=self.poses['warehouse_forklift'];return x,y,yaw(q)

    def snapshot(self):
        return dict(stage=self.stage,lift_measured=self.lift,lift_target=self.goal,
                    lift_command_sent=self.sent_lift,controller='force_position_pid',
                    shelf_height=SHELF_HEIGHT,travel_speed=TRAVEL_SPEED,
                    pickup_speed=PICKUP_SPEED,commanded_linear_speed=self.motion[0],measured_linear_speed=self.measured_speed,
                    empty_approach_kmh=EMPTY_APPROACH_SPEED*3.6,empty_return_kmh=EMPTY_SPEED*3.6,
                    lift_up_rate=self.lift_rates[0],lift_down_rate=self.lift_rates[1],
                    peak_measured_kmh=self.peak_speed*3.6,
                    poses=self.poses,feedback_age={k:time.monotonic()-t for k,t in self.stamps.items()})

    def publish(self,stop=False):
        if not rclpy.ok():return
        msg=Twist();msg.linear.x=0. if stop else self.motion[0];msg.angular.z=0. if stop else self.motion[1];self.vel.publish(msg)
        dt=0. if self.sim_time is None or self.lift_ramp_stamp is None else self.sim_time-self.lift_ramp_stamp
        self.lift_ramp_stamp=self.sim_time
        if not stop:
            # Rates use simulation seconds, independent of the GUI real-time factor.
            self.sent_lift=lift_ramp(self.sent_lift,self.goal,dt,*self.lift_rates)
        m=Float64();m.data=float(self.sent_lift);self.lifter.publish(m)

    def fresh(self):
        now=time.monotonic()
        return self.lift is not None and now-self.lift_stamp<1. and all(now-self.stamps.get(n,0)<1. for n in ['warehouse_forklift','pallet','test_box'])

    def tick(self,duration=.05,check=True):
        until=time.monotonic()+duration
        while time.monotonic()<until:
            if not rclpy.ok():raise KeyboardInterrupt
            for p in self.processes:
                if p.poll() is not None:raise RuntimeError('Gazebo or the ROS bridge exited. See test_logs/gazebo_trial.log.')
            rclpy.spin_once(self,timeout_sec=.02)
            if check and not self.fresh():
                # A stale measurement never authorizes further base motion.
                self.publish(stop=True);deadline=time.monotonic()+8
                while not self.fresh() and time.monotonic()<deadline:
                    rclpy.spin_once(self,timeout_sec=.05);self.publish(stop=True)
                if not self.fresh():raise RuntimeError('Fresh model/joint feedback stopped; base has been stopped.')
            if check and self.require_load:self.check_load()
            now=time.monotonic()
            if now-self.last_send>=.05:self.publish();self.last_send=now
            if now-self.last_progress>=2:
                (self.logs/'live_progress.json').write_text(json.dumps(self.snapshot(),indent=2));self.last_progress=now

    def announce(self,text):
        self.stage=text;print('\nTEST: '+text,flush=True)

    def check_load(self):
        px,py,pz,pq=self.poses['pallet'];bx,by,bz,bq=self.poses['test_box'];x,y,h=self.base()
        dx,dy=px-x,py-y
        local=(math.cos(h)*dx+math.sin(h)*dy,-math.sin(h)*dx+math.cos(h)*dy)
        if self.carry_offset and (abs(local[0]-self.carry_offset[0])>.065 or abs(local[1]-self.carry_offset[1])>.045):
            raise RuntimeError('Pallet shifted on the forks; stopping before further travel.')
        hx,hy,hz=half_extents(pq,(.8,.6,.14))
        if not box_on_pallet(self.poses['pallet'],self.poses['test_box']):
            raise RuntimeError('Box is no longer supported on the pallet.')
        if pz-hz<.045:raise RuntimeError('Loaded pallet is too close to the floor during travel.')

    def move_lift(self,target,timeout=35,loaded=None):
        loaded=self.require_load if loaded is None else loaded
        self.lift_rates=(LOADED_LIFT_RATE,LOADED_LOWER_RATE) if loaded else (EMPTY_LIFT_RATE,EMPTY_LOWER_RATE)
        self.motion=(0.,0.);self.goal=float(target);deadline=time.monotonic()+timeout;stable=None
        start=self.lift;began=time.monotonic();last_print=0.
        rate=self.lift_rates[0] if target>=start else self.lift_rates[1]
        deadline=time.monotonic()+max(timeout,abs(target-start)/rate*4+10)
        print(f'  Lift target {target:.3f} m; current {self.lift:.3f} m; target rate {rate:.2f} m/s ({"loaded" if loaded else "empty"})',flush=True)
        while time.monotonic()<deadline:
            self.tick()
            if abs(self.lift-target)<.008:
                stable=stable or time.monotonic()
                if time.monotonic()-stable>.6:
                    print(f'  Lift verified at {self.lift:.3f} m',flush=True);return
            else:stable=None
            if time.monotonic()-began>10 and abs(target-start)>.05 and abs(self.lift-start)<.003:
                raise RuntimeError(f'Force-controlled lift did not respond: requested {target:.3f} m, published {self.sent_lift:.3f} m, measured {self.lift:.3f} m. See the captured topic and plugin diagnostics.')
            if time.monotonic()-last_print>2:
                print(f'  Raising/lowering: measured {self.lift:.3f} m, target {target:.3f} m',flush=True);last_print=time.monotonic()
        raise RuntimeError(f'Lift timed out at {self.lift:.3f} m, target {target:.3f} m.')

    def correct_alignment(self,x,y,final_heading):
        """A bounded, measured correction in this scene's empty approach lane."""
        self.motion=(0.,0.);self.tick(.8)
        pose=self.base();bearing=math.atan2(y-pose[1],x-pose[0])
        direction=1 if math.cos(wrap(bearing-pose[2]))>=0 else -1
        deadline=time.monotonic()+65;last_print=0.
        old_stage=self.stage;self.announce('Correcting sideways drift in CLEAR space before shelf lifting')
        try:
            while time.monotonic()<deadline:
                self.tick();pose=self.base()
                # Rack starts at X=1.925. With the load carried low and the
                # base inside this corridor, the correction stays in clear space.
                if not .02<pose[0]<.34 or abs(pose[1]-y)>.05:
                    raise RuntimeError('Alignment correction left its clear-space corridor; load held.')
                v,w,done=point_command(pose,x,y,direction);self.motion=(v,w)
                if done:
                    self.motion=(0.,0.);self.tick(.5);self.turn(final_heading)
                    if math.hypot(self.base()[0]-x,self.base()[1]-y)>.025:
                        raise RuntimeError('Position shifted during final alignment; stopping before shelf approach.')
                    self.stage=old_stage
                    print('  Clear-lane position corrected; proceeding to the shelf lift.',flush=True)
                    return
                if time.monotonic()-last_print>3:
                    print(f'  Correcting ({pose[0]:.3f}, {pose[1]:.3f}) -> ({x:.3f}, {y:.3f})',flush=True);last_print=time.monotonic()
            raise RuntimeError('Clear-lane alignment correction timed out.')
        finally:self.motion=(0.,0.);self.publish(stop=True)

    def drive(self,x,y,heading,timeout=110,speed=TRAVEL_SPEED,cross_tolerance=.025,allow_alignment=False,recovery_heading=None):
        deadline=time.monotonic()+timeout;stable=None;last_print=0.
        try:
            while time.monotonic()<deadline:
                self.tick();pose=self.base()
                dx,dy=x-pose[0],y-pose[1]
                along=dx*math.cos(heading)+dy*math.sin(heading)
                cross=-dx*math.sin(heading)+dy*math.cos(heading)
                if allow_alignment and abs(along)<.03 and abs(cross)>.020:
                    self.correct_alignment(x,y,heading if recovery_heading is None else recovery_heading)
                    return
                v,w,arrived=lane_command(pose,x,y,heading,speed,cross_tolerance);self.motion=(v,w)
                if abs(along)<.009 and abs(cross)>=cross_tolerance:
                    raise RuntimeError(f'Lane endpoint cross error {abs(cross):.3f} m exceeds {cross_tolerance:.3f} m. Stopping instead of waiting without a possible forward correction.')
                if arrived:
                    stable=stable or time.monotonic()
                    if time.monotonic()-stable>.4:return
                else:stable=None
                if time.monotonic()-last_print>5:
                    measured='waiting for stamped poses' if self.measured_speed is None else f'{self.measured_speed:.3f} m/s ({self.measured_speed*3.6:.2f} km/h)'
                    print(f'  Base ({pose[0]:.3f}, {pose[1]:.3f}), target ({x:.3f}, {y:.3f}); command {v:.3f} m/s ({v*3.6:.2f} km/h), measured {measured}',flush=True);last_print=time.monotonic()
            raise RuntimeError('Driving timed out before reaching the measured waypoint.')
        finally:self.motion=(0.,0.);self.publish(stop=True)

    def turn(self,heading):
        deadline=time.monotonic()+70
        try:
            while time.monotonic()<deadline:
                self.tick();error=wrap(heading-self.base()[2]);self.motion=(0.,clamp(.8*error,-TURN_SPEED,TURN_SPEED))
                if abs(error)<.012:
                    self.motion=(0.,0.);self.tick(.5);return
            raise RuntimeError('Turning timed out.')
        finally:self.motion=(0.,0.);self.publish(stop=True)

    def run_test(self):
        self.announce('1/9 Waiting for feedback and checking the empty lift')
        deadline=time.monotonic()+40
        while not self.fresh() and time.monotonic()<deadline:self.tick(check=False)
        if not self.fresh():raise RuntimeError('Missing startup feedback; inspect gazebo_trial.log.')
        self.tick(1.)
        x,y,h=self.base()
        if abs(x-START_X)>.03 or abs(y-LANE_Y)>.02 or abs(h)>.025:
            raise RuntimeError('Automatic straight-lane scene was not loaded. Restart using this launcher.')
        self.move_lift(.20);self.move_lift(0.)

        self.announce('2/9 Empty travel at up to 6 km/h, then slow pallet pickup')
        initial_pz=self.poses['pallet'][2];initial_bz=self.poses['test_box'][2]
        self.drive(SLOW_APPROACH_X,LANE_Y,0.,speed=EMPTY_APPROACH_SPEED);self.tick(.8)
        self.drive(PICKUP_BASE_X,LANE_Y,0.,speed=PICKUP_SPEED);self.tick(.8)
        px,py,pz,pq=self.poses['pallet'];x,y,h=self.base()
        if abs(px-PICKUP_X)>.035 or abs(py-LANE_Y)>.02 or abs(y-LANE_Y)>.015 or abs(h)>.025:
            raise RuntimeError('Pallet moved or forks are misaligned before pickup.')

        self.announce('3/9 Lifting and verifying that BOTH pallet and box rise')
        self.move_lift(.16,loaded=True);self.tick(1.)
        px,py,pz,pq=self.poses['pallet'];bx,by,bz,bq=self.poses['test_box'];x,y,h=self.base()
        if pz<initial_pz+.075 or bz<initial_bz+.075:
            raise RuntimeError('Forks moved but the pallet/box did not rise; pickup has not passed.')
        self.carry_offset=(math.cos(h)*(px-x)+math.sin(h)*(py-y),-math.sin(h)*(px-x)+math.cos(h)*(py-y))
        self.require_load=True;self.check_load()
        hx,hy,hz=half_extents(pq,(.8,.6,.14))
        if px+hx>1.885:raise RuntimeError('Pickup is too close to the rack for vertical lifting.')

        self.announce('4/9 Raising to SECOND-SHELF approach height (same as manual key 2)')
        self.move_lift(APPROACH_LIFT,timeout=60);self.tick(.8)
        px,py,pz,pq=self.poses['pallet'];hx,hy,hz=half_extents(pq,(.8,.6,.14))
        if not SHELF_HEIGHT+.035<pz-hz<SHELF_HEIGHT+.085 or pz+hz+.4>SHELF_HEIGHT+.635:
            raise RuntimeError('Measured loaded pallet does not clear the second shelf and shelf above.')
        print(f'  VERIFIED: pallet bottom {pz-hz:.3f} m; destination shelf {SHELF_HEIGHT:.2f} m.',flush=True)

        self.announce('5/9 Moving straight over the second shelf')
        target_x=2.4-self.carry_offset[0]
        if not 1.10<target_x<1.28:raise RuntimeError('Unexpected pallet offset; insertion cancelled.')
        self.drive(target_x,LANE_Y,0.,speed=PRECISE_SPEED);self.tick(.8)
        px,py,pz,pq=self.poses['pallet'];hx,hy,hz=half_extents(pq,(.8,.6,.14))
        if abs(px-2.4)+hx>.465 or abs(py-LANE_Y)+hy>.51:
            raise RuntimeError('The entire pallet is not above the shelf; refusing to lower.')

        self.announce('6/9 Lowering onto the SECOND shelf (same as manual key P)')
        self.require_load=False;self.move_lift(WITHDRAW_LIFT,loaded=True);self.tick(1.5)
        if not supported(self.poses['pallet'],self.poses['test_box']):
            raise RuntimeError('Load has not settled on the second shelf; holding forks for inspection.')
        print('  VERIFIED: pallet bottom is on the 1.20 m shelf; box is supported on pallet.',flush=True)

        self.announce('7/9 Reversing to withdraw the forks')
        self.drive(PICKUP_BASE_X,LANE_Y,0.,speed=WITHDRAW_SPEED);self.tick(1.)
        if not supported(self.poses['pallet'],self.poses['test_box']):
            raise RuntimeError('Load moved during withdrawal; placement did not pass.')
        px,py,pz,pq=self.poses['pallet'];hx,hy,hz=half_extents(pq,(.8,.6,.14))
        if self.base()[0]+1.52>px-hx-.04:
            raise RuntimeError('Forks have not fully cleared the pallet; refusing to lower further.')

        self.announce('8/9 Lowering the EMPTY forks faster after clearance')
        self.move_lift(0.,loaded=False)
        self.announce('9/9 Empty return at up to 8 km/h, slowing to stop')
        self.drive(START_X,LANE_Y,0.,speed=EMPTY_SPEED);self.tick(.8)
        if not supported(self.poses['pallet'],self.poses['test_box']):
            raise RuntimeError('Final shelf-support verification failed.')
        x,y,h=self.base()
        if abs(x-START_X)>.025 or abs(y-LANE_Y)>.025 or abs(h)>.025:
            raise RuntimeError('Load placed, but return-to-start verification failed.')
        self.announce('PASS: second-shelf placement, fork withdrawal and return verified')


def pause_world():
    try:
        subprocess.run(['gz','service','-s','/world/forklift_test/control','--reqtype','gz.msgs.WorldControl',
                        '--reptype','gz.msgs.Boolean','--timeout','2000','--req','pause: true'],capture_output=True,timeout=4)
    except (OSError,subprocess.TimeoutExpired):pass

def inspect(node,gazebo):
    if gazebo is None or gazebo.poll() is not None:return
    if node:node.motion=(0.,0.);node.publish(stop=True)
    pause_world()
    print('\nGazebo stays OPEN (pause requested). Inspect the scene; close its window or press Ctrl+C here when finished.',flush=True)
    try:
        while gazebo.poll() is None:
            if node and rclpy.ok():rclpy.spin_once(node,timeout_sec=.1);node.publish(stop=True)
            else:time.sleep(.1)
    except KeyboardInterrupt:pass

def stop_process(p):
    if p is None or p.poll() is not None:return
    try:os.killpg(p.pid,signal.SIGINT);p.wait(timeout=5)
    except (ProcessLookupError,subprocess.TimeoutExpired):
        try:os.killpg(p.pid,signal.SIGTERM)
        except ProcessLookupError:pass

def capture_diagnostics(logs):
    """Capture the trial's own partition, rather than asking for manual commands
    from a terminal that cannot see this isolated Gazebo instance."""
    out=[]
    for command in [['gz','topic','-i','-t','/forklift/lift_cmd'],
                    ['gz','topic','-i','-t','/forklift/joint_states'],
                    ['gz','topic','-i','-t','/forklift/cmd_vel']]:
        try:
            p=subprocess.run(command,capture_output=True,text=True,timeout=3)
            out.append(' '.join(command)+'\n'+p.stdout+p.stderr)
        except subprocess.TimeoutExpired:out.append(' '.join(command)+'\nTimed out.')
    (logs/'controller_diagnostics.txt').write_text('\n\n'.join(out))

def main():
    if os.name!='posix':raise SystemExit('Run in Ubuntu/WSL with ROS 2 Jazzy sourced.')
    root=Path(__file__).resolve().parent;logs=root/'test_logs';logs.mkdir(exist_ok=True)
    temp=Path(tempfile.mkdtemp(prefix='forklift_trial_'));world=temp/'automatic_test.sdf'
    prepare_world(root/'forklift_test.sdf',world,straight_test=True)
    os.environ['GZ_PARTITION']='forklift_trial_'+str(os.getpid())
    os.environ['ROS_DOMAIN_ID']=str(60+os.getpid()%40)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST';configure_dds(temp)
    bridge_topics=['/forklift/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                   '/forklift/lift_cmd@std_msgs/msg/Float64]gz.msgs.Double',
                   '/forklift/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']
    bridge_topics += ['/trial/'+n+'/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for n in ['warehouse_forklift','pallet','test_box']]
    gazebo=bridge=node=None;rc=1
    with (logs/'gazebo_trial.log').open('w',encoding='utf-8') as log:
        try:
            print('Forklift trial v9: ADAPTIVE SPEEDS; 6 km/h approach, 8 km/h empty return.\n9 feedback-checked steps: pickup, raise, insert, lower, reverse, return.\nSlow pickup 0.18 m/s; insertion 0.10 m/s; loaded lift 0.06 m/s; empty lowering 0.25 m/s.\nLog: '+str(logs/'gazebo_trial.log'),flush=True)
            gazebo=subprocess.Popen(['gz','sim','-r','-v','4',str(world)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            bridge=subprocess.Popen(['ros2','run','ros_gz_bridge','parameter_bridge']+bridge_topics,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init();node=Trial(logs,[gazebo,bridge]);node.run_test();rc=0
        except KeyboardInterrupt:print('\nTest interrupted. Holding for inspection.',flush=True)
        except Exception as exc:
            print('\nTEST STOPPED: '+str(exc),flush=True)
            print('See '+str(logs/'gazebo_trial.log'),flush=True)
            reason=str(exc)
            if node:node.motion=(0.,0.);node.publish(stop=True)
            pause_world();capture_diagnostics(logs)
        finally:
            report=node.snapshot() if node else {}
            report.update(result='PASS' if rc==0 else 'STOPPED',reason=locals().get('reason','' if rc==0 else 'Interrupted or startup failed'))
            (logs/'trial_result.json').write_text(json.dumps(report,indent=2))
            try:inspect(node,gazebo)
            finally:
                if node:node.destroy_node()
                if rclpy.ok():rclpy.shutdown()
                stop_process(bridge);stop_process(gazebo)
    return rc

if __name__=='__main__':sys.exit(main())
