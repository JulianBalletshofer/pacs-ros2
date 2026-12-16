#!/usr/bin/env python3
"""Closed-loop check of the ROS 2 safety_shield_node (PACS) on the Panda.

Publishes dummy human measurements (far -> hand close to the robot -> far) and
one joint-space goal, records /desired_joint_states and /safety_flag from the
safety_shield_node and checks that the robot brakes while the human is close
and still reaches the goal afterwards. Prints "[ros] CHECK ...: PASS|FAIL".
"""
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray

GOAL = [0.6, 0.4, -0.3, -1.2, 0.3, 1.2, 0.4]
FAR = [(0.0, -10.0, 0.0)] * 9
HUMAN_IN, HUMAN_OUT, T_END = 3.0, 6.0, 25.0


class Checker(Node):
    def __init__(self):
        super().__init__('pacs_closed_loop_check')
        self.hum_pub = self.create_publisher(Float32MultiArray, '/human_measurements', 10)
        self.goal_pub = self.create_publisher(JointState, 'goal_joint_states', 10)
        self.create_subscription(JointState, 'desired_joint_states', self.on_state, 100)
        self.create_subscription(Bool, 'safety_flag', self.on_flag, 100)
        self.t0 = self.get_clock().now()
        self.samples = []  # (t, q, speed)
        self.flags = []  # (t, safe)
        self.goal_sent = 0
        self.create_timer(0.01, self.tick)

    def now(self):
        return (self.get_clock().now() - self.t0).nanoseconds * 1e-9

    def tick(self):
        t = self.now()
        pts = list(FAR)
        if HUMAN_IN <= t < HUMAN_OUT:
            pts[2] = (0.6, 0.3, 0.45)
        msg = Float32MultiArray()
        msg.data = [float(v) for p in pts for v in p]
        self.hum_pub.publish(msg)
        if t > 1.0 and self.goal_sent < 3:
            goal = JointState()
            goal.name = [f'panda_joint{i + 1}' for i in range(7)]
            goal.position = GOAL
            self.goal_pub.publish(goal)
            self.goal_sent += 1

    def on_state(self, msg):
        speed = math.sqrt(sum(v * v for v in msg.velocity))
        self.samples.append((self.now(), list(msg.position), speed))

    def on_flag(self, msg):
        self.flags.append((self.now(), msg.data))


def main():
    rclpy.init()
    node = Checker()
    while rclpy.ok() and node.now() < T_END:
        rclpy.spin_once(node, timeout_sec=0.05)
    s, f = node.samples, node.flags
    node.destroy_node()
    rclpy.shutdown()
    if not s:
        print('[ros] CHECK no desired_joint_states received: FAIL')
        return 1
    err = math.dist(s[-1][1], GOAL)
    vmax_before = max((v for t, _, v in s if 1.0 < t < HUMAN_IN), default=0.0)
    vmin_human = min((v for t, _, v in s if HUMAN_IN + 1.0 < t < HUMAN_OUT), default=-1.0)
    unsafe = sum(1 for t, ok in f if not ok)
    unsafe_human = sum(1 for t, ok in f if not ok and HUMAN_IN <= t < HUMAN_OUT + 0.5)
    print(f'[ros] received {len(s)} desired_joint_states, {len(f)} safety flags '
          f'({unsafe} unsafe, {unsafe_human} while human close)')
    print(f'[ros] speed before human {vmax_before:.3f} rad/s, min speed while human close '
          f'{vmin_human:.4f} rad/s, final distance to goal {err:.5f} rad')
    ok = vmax_before > 0.05 and unsafe_human > 0 and vmin_human < 0.2 * vmax_before and err < 1e-2
    print(f'[ros] CHECK node moves, brakes when the human is close and reaches the goal: '
          f'{"PASS" if ok else "FAIL"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
