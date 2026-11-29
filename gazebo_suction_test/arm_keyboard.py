#!/usr/bin/env python3
"""Terminal keyboard control for the warehouse robot's Gazebo joint topics."""
import argparse
import math
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

LIMITS = {
    'arm_yaw_joint': (-2.967060, 2.967060),
    'shoulder_joint': (-1.396263, 1.396263),
    'elbow_joint': (-2.007129, 2.007129),
    'wrist_pitch_joint': (-1.745329, 1.745329),
    'wrist_roll_joint': (-3.141593, 3.141593),
}
KEYS = {
    'a': ('arm_yaw_joint', 1), 'd': ('arm_yaw_joint', -1),
    'w': ('shoulder_joint', 1), 's': ('shoulder_joint', -1),
    'q': ('elbow_joint', 1), 'e': ('elbow_joint', -1),
    'r': ('wrist_pitch_joint', 1), 'f': ('wrist_pitch_joint', -1),
    'z': ('wrist_roll_joint', 1), 'c': ('wrist_roll_joint', -1),
}
HELP = '''
ARM KEYBOARD — focus THIS terminal (leave the car stopped)
  A / D   arm base yaw      W / S   shoulder
  Q / E   elbow            R / F   wrist pitch
  Z / C   wrist roll
  SPACE   hold the current measured joint angles
  G       suction ON       B       suction OFF / release
  H       show help        ESC or Ctrl+C   exit and hold

Each key nudges a joint target; holding it repeats according to your keyboard.
Releasing a key leaves the last target held. These are joint movements, not
Cartesian cup-up/cup-down commands. Suction requires the updated plugin.
'''


def next_target(current, delta, bounds):
    return max(bounds[0], min(bounds[1], current + delta))


class ArmKeyboard(Node):
    def __init__(self, step):
        super().__init__('warehouse_arm_keyboard')
        self.step = step
        self.positions = {}
        self.targets = {}
        self.last_feedback = 0.0
        self.last_key_time = 0.0
        self.attached = None
        self.publishers_by_joint = {
            j: self.create_publisher(Float64, '/arm/' + j + '/cmd_pos', 10)
            for j in LIMITS
        }
        self.suction = self.create_publisher(Bool, '/suction/enable', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Bool, '/suction/attached', self.on_attachment, 10)

    def on_joints(self, message):
        changed = False
        for name, position in zip(message.name, message.position):
            if name in LIMITS and math.isfinite(position):
                self.positions[name] = position
                self.targets.setdefault(name, position)
                changed = True
        if changed:
            self.last_feedback = time.monotonic()

    def on_attachment(self, message):
        if self.attached != message.data:
            print('\nSuction attached: ' + str(message.data), flush=True)
        self.attached = message.data

    def fresh(self):
        return len(self.positions) == len(LIMITS) and time.monotonic() - self.last_feedback < 1.0

    def hold(self):
        if not self.fresh():
            print('\nNo fresh joint feedback; leaving existing targets unchanged.', flush=True)
            return
        for joint, position in self.positions.items():
            target = next_target(position, 0, LIMITS[joint])
            self.targets[joint] = target
            self.publishers_by_joint[joint].publish(Float64(data=target))
        print('\nHolding current measured arm pose.', flush=True)

    def key(self, key):
        if key == 'h':
            print(HELP, flush=True)
        elif key == ' ':
            self.hold()
        elif key in ('g', 'b'):
            if self.suction.get_subscription_count() == 0:
                print('\nSuction bridge is not connected. Start the updated plugin test first.', flush=True)
                return
            enabled = key == 'g'
            self.suction.publish(Bool(data=enabled))
            print('\nSuction ' + ('ON requested; wait for attached=True.' if enabled else 'OFF / RELEASE requested.'), flush=True)
        elif key in KEYS:
            if not self.fresh():
                print('\nWaiting for /joint_states. Is Gazebo playing?', flush=True)
                return
            # Limit rapid keyboard repeats; keep changes small.
            now = time.monotonic()
            if now - self.last_key_time < 0.06:
                return
            joint, direction = KEYS[key]
            target = next_target(self.targets[joint], direction * self.step, LIMITS[joint])
            self.targets[joint] = target
            self.publishers_by_joint[joint].publish(Float64(data=target))
            self.last_key_time = now
            print('\r' + joint + ': target ' + format(target, '+.3f') + ' rad          ', end='', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--step', type=float, default=0.03,
                        help='radians per keypress; default 0.03 (1.7 degrees)')
    args = parser.parse_args()
    if not 0.001 <= args.step <= 0.10:
        parser.error('--step must be between 0.001 and 0.10 radians')
    if not sys.stdin.isatty():
        parser.error('Run in an interactive Ubuntu terminal, not through a pipe.')
    rclpy.init()
    node = ArmKeyboard(args.step)
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    print(HELP, flush=True)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if select.select([sys.stdin], [], [], 0.02)[0]:
                key = sys.stdin.read(1)
                if key in ('\x1b', '\x03'):
                    break
                node.key(key.lower())
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)
        if rclpy.ok():
            node.hold()
            # Allow queued hold commands to leave before closing the node.
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('\nArm keyboard closed. Suction state was not changed.')


if __name__ == '__main__':
    main()
