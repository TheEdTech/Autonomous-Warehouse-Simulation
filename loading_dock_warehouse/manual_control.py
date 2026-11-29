#!/usr/bin/env python3
"""Manual forklift driving and lifting through persistent ROS publishers."""
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import time
from warehouse_support import Trial, configure_dds, prepare_world, inspect, stop_process, rclpy

HELP='''
MANUAL FORKLIFT — keep keyboard focus in THIS terminal
W/S forward/reverse       A/D turn left/right
Q/E forward left/right    Z/C reverse left/right
R/F lift up/down 5 cm     G lower fully
H hold lift              SPACE stop driving AND hold lift
+/- change drive speed    X or Ctrl+C stop and pause for inspection
1 first-shelf approach (0.60 m lift travel)
2 second-shelf approach (1.30 m lift travel)
P second-shelf placement/withdrawal height (1.205 m lift travel)
Insert forks UNDER the pallet top deck before lifting.
No suction, grab key, fork tilt or sideways drive is included in this model.
'''

def key_action(key,speed,goal,measured):
    drive={'w':(speed,0.),'s':(-speed,0.),'a':(0.,.30),'d':(0.,-.30),
           'q':(speed,.20),'e':(speed,-.20),'z':(-speed,-.20),'c':(-speed,.20)}
    if key in drive:return speed,goal,drive[key],'drive'
    if key in ('+','='):return min(.40,round(speed+.05,3)),goal,(0.,0.),'speed'
    if key=='-':return max(.05,round(speed-.05,3)),goal,(0.,0.),'speed'
    if key in (' ','h'):return speed,max(0.,min(1.35,measured)),(0.,0.),'hold'
    if key=='r':return speed,min(1.35,round(goal+.05,3)),(0.,0.),'lift'
    if key=='f':return speed,max(0.,round(goal-.05,3)),(0.,0.),'lift'
    if key in ('g','1','2','p'):
        return speed,{'g':0.,'1':.60,'2':1.30,'p':1.205}[key],(0.,0.),'lift'
    return speed,goal,None,'none'

def keyboard(node):
    import termios, tty
    old=termios.tcgetattr(sys.stdin);speed=.18;drive_until=0.;last_status=0.
    node.stage='Manual control';node.goal=max(0.,min(1.35,node.lift));node.sent_lift=node.goal
    print(HELP,flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin],[],[],0)[0]:
                key=sys.stdin.read(1).lower()
                if key in ('x','\x03'):return
                speed,goal,motion,action=key_action(key,speed,node.goal,node.lift);node.goal=goal
                if motion is not None:node.motion=motion
                if action=='drive':drive_until=time.monotonic()+.30
                elif action!='none':drive_until=0.
                if action=='hold':node.sent_lift=node.goal
                if action!='none':print(f'  Speed {speed:.2f} m/s | lift target {goal:.3f} m | measured {node.lift:.3f} m',flush=True)
            if time.monotonic()>drive_until:node.motion=(0.,0.)
            node.tick(.02)
            if time.monotonic()-last_status>5:
                print(f'  Lift measured {node.lift:.3f} m, target {node.goal:.3f} m. SPACE stops; X exits.',flush=True)
                last_status=time.monotonic()
    finally:
        termios.tcsetattr(sys.stdin,termios.TCSADRAIN,old);node.motion=(0.,0.)
        if node.lift is not None:node.goal=node.sent_lift=max(0.,min(1.35,node.lift))
        node.publish(stop=True)

def main():
    if os.name!='posix' or not sys.stdin.isatty():raise SystemExit('Run in an interactive Ubuntu terminal with ROS 2 Jazzy sourced.')
    root=Path(__file__).resolve().parent;logs=root/'manual_logs';logs.mkdir(exist_ok=True)
    temp=Path(tempfile.mkdtemp(prefix='forklift_manual_'));world=temp/'manual_world.sdf'
    prepare_world(root/'warehouse_world.sdf',world)
    os.environ['GZ_PARTITION']='forklift_manual_'+str(os.getpid());os.environ['ROS_DOMAIN_ID']=str(60+os.getpid()%40)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST';configure_dds(temp)
    topics=['/forklift/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/forklift/lift_cmd@std_msgs/msg/Float64]gz.msgs.Double',
            '/forklift/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']
    topics+=['/trial/'+n+'/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for n in ['warehouse_forklift','pallet','test_box']]
    gazebo=bridge=node=None;rc=0
    with (logs/'gazebo_manual.log').open('w',encoding='utf-8') as log:
        try:
            print('Starting a custom LOADING-DOCK WAREHOUSE. No automatic route will run.',flush=True)
            gazebo=subprocess.Popen(['gz','sim','-r','-v','3',str(world)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            bridge=subprocess.Popen(['ros2','run','ros_gz_bridge','parameter_bridge']+topics,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init();node=Trial(logs,[gazebo,bridge]);deadline=time.monotonic()+40
            while not node.fresh() and time.monotonic()<deadline:node.tick(check=False)
            if not node.fresh():raise RuntimeError('Missing simulator feedback. See manual_logs/gazebo_manual.log.')
            keyboard(node)
        except KeyboardInterrupt:pass
        except Exception as exc:
            print('\nMANUAL CONTROL STOPPED: '+str(exc)+'\nLog: '+str(logs/'gazebo_manual.log'),flush=True);rc=1
        finally:
            try:inspect(node,gazebo)
            finally:
                if node:node.destroy_node()
                if rclpy.ok():rclpy.shutdown()
                stop_process(bridge);stop_process(gazebo)
    return rc

if __name__=='__main__':sys.exit(main())
