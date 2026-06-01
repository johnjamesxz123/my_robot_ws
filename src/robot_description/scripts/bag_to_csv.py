#!/usr/bin/env python
import rosbag
import csv
import sys
from tf.transformations import euler_from_quaternion

def extract(bag_file, csv_file):
    bag = rosbag.Bag(bag_file)
    latest_cmd = None

    with open(csv_file, 'w') as f:
        writer = csv.writer(f)
        # 表头
        writer.writerow([
            'time', 
            'cmd_vx', 'cmd_vz',
            'odom_x', 'odom_y', 'odom_yaw',
            'odom_vx', 'odom_vz'
        ])

        for topic, msg, t in bag.read_messages(topics=['/cmd_vel', '/odom']):
            if topic == '/cmd_vel':
                # 更新最新的速度指令
                latest_cmd = msg
            elif topic == '/odom' and latest_cmd is not None:
                # 提取里程计位置
                pos = msg.pose.pose.position
                quat = msg.pose.pose.orientation
                # 将四元数转换为偏航角 (yaw)
                (_, _, yaw) = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
                # 提取里程计给出的实际速度
                twist = msg.twist.twist
                writer.writerow([
                    t.to_sec(),
                    latest_cmd.linear.x, latest_cmd.angular.z,
                    pos.x, pos.y, yaw,
                    twist.linear.x, twist.angular.z
                ])
    bag.close()
    print("CSV 已保存到", csv_file)

if __name__ == '__main__':
    if len(sys.argv) != 3:
        print("用法: python bag_to_csv.py <input.bag> <output.csv>")
        sys.exit(1)
    extract(sys.argv[1], sys.argv[2])