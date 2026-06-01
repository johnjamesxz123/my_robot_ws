#!/usr/bin/env python3
"""
Simple node that converts /cmd_vel (geometry_msgs/Twist) into four mecanum wheel
angular velocities and publishes /robot/joint_states (sensor_msgs/JointState) so
that robot_state_publisher can update TF in RViz for simulation visualization.

Parameters (rosparam, optional):
  ~wheel_radius (m) default 0.03
  ~wheel_base_l (m) distance from center to front/back (half length) default 0.08
  ~wheel_base_w (m) distance from center to left/right (half width) default 0.103
  ~rate (Hz) publish rate default 50
  ~joint_names list default ["joint_1","joint_2","joint_3","joint_4"]

This node integrates wheel angular velocity to produce joint positions for visualization.
"""
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
import threading
import time


class MecanumDriver(object):
    def __init__(self):
        rospy.init_node('mecanum_cmdvel_to_jointstate', anonymous=False)

        self.wheel_radius = rospy.get_param('~wheel_radius', 0.03)
        # half-length (front/back) and half-width (left/right)
        self.l = rospy.get_param('~wheel_base_l', 0.08)
        self.w = rospy.get_param('~wheel_base_w', 0.103)
        self.rate_hz = rospy.get_param('~rate', 50)
        self.joint_names = rospy.get_param('~joint_names', ['joint_1', 'joint_2', 'joint_3', 'joint_4'])

        # Map our robot.xacro joint ordering:
        # joint_1: right_back
        # joint_2: left_back
        # joint_3: right_front
        # joint_4: left_front

        self.lock = threading.Lock()
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0

        # wheel angular velocities (rad/s) for joints in order [j1,j2,j3,j4]
        self.wheel_vel = [0.0, 0.0, 0.0, 0.0]
        # integrated wheel positions (rad)
        self.wheel_pos = [0.0, 0.0, 0.0, 0.0]

        rospy.Subscriber('/cmd_vel', Twist, self.cmdvel_cb, queue_size=1)

        self.pub = rospy.Publisher('/robot/joint_states', JointState, queue_size=1)

        self.last_time = rospy.Time.now()

    def cmdvel_cb(self, msg):
        with self.lock:
            self.vx = msg.linear.x
            self.vy = msg.linear.y
            self.omega = msg.angular.z

    def compute_wheel_velocities(self, vx, vy, omega):
        # Using convention: front_left, front_right, rear_left, rear_right
        # But our joint order: [rear_right (j1), rear_left (j2), front_right (j3), front_left (j4)]
        r = self.wheel_radius
        R = self.l + self.w

        # equations (rad/s)
        w_fl = (1.0 / r) * (vx - vy - R * omega)
        w_fr = (1.0 / r) * (vx + vy + R * omega)
        w_rl = (1.0 / r) * (vx + vy - R * omega)
        w_rr = (1.0 / r) * (vx - vy + R * omega)

        # Map to joint order [j1=rear_right, j2=rear_left, j3=front_right, j4=front_left]
        return [w_rr, w_rl, w_fr, w_fl]

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            dt = (now - self.last_time).to_sec() if self.last_time is not None else 0.0
            if dt <= 0.0:
                dt = 1.0 / float(self.rate_hz)

            with self.lock:
                vx = self.vx
                vy = self.vy
                omega = self.omega

            self.wheel_vel = self.compute_wheel_velocities(vx, vy, omega)

            # integrate positions
            for i in range(4):
                self.wheel_pos[i] += self.wheel_vel[i] * dt

            js = JointState()
            js.header.stamp = now
            js.name = self.joint_names
            js.position = list(self.wheel_pos)
            js.velocity = list(self.wheel_vel)

            self.pub.publish(js)

            self.last_time = now
            rate.sleep()


if __name__ == '__main__':
    node = MecanumDriver()
    try:
        node.spin()
    except rospy.ROSInterruptException:
        pass
