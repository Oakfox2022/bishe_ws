#!/usr/bin/env python3
# -*- encoding: utf-8 -*-
'''
@file          :generator.py
@Description   :基于URDF生成机器人模型
@Date          :2024/12/12 17:27:48
@Autor         :Leo
@Version       :v1.0
'''

import os
import sys
import rclpy
from gazebo_msgs.srv import SpawnEntity

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('generator_robot')
    cli = node.create_client(SpawnEntity, '/spawn_entity')

    content = sys.argv[1] # launch文件传入URDF参数

    req = SpawnEntity.Request()
    req.name = "twinsbot"
    req.xml = content
    req.robot_namespace = ""
    req.reference_frame = "world"

    while not cli.wait_for_service(timeout_sec=5.0):
        node.get_logger().info('service not available, waiting again...')

    future = cli.call_async(req)
    rclpy.spin_until_future_complete(node, future)

    if future.result() is not None:
        node.get_logger().info(
            'Result ' + str(future.result().success) + " " + future.result().status_message)
    else:
        node.get_logger().info('Service call failed %r' % (future.exception(),))

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
