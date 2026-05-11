#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class TaskManager(Node):

    def __init__(self):
        super().__init__('task_manager')

        self.detect_client = self.create_client(
            Trigger, '/bolt_task_planner/trigger_execution/enable')
        self.plan_client = self.create_client(
            Trigger, 'plan_to_pose')

        self.timer = self.create_timer(
            1.0, self.run_pipeline)

        self.pipeline_done = False

    def run_pipeline(self):
        if self.pipeline_done:
            return

        # Wait for services
        if not self.detect_client.service_is_ready():
            self.get_logger().info('Waiting for detect service...')
            return

        if not self.plan_client.service_is_ready():
            self.get_logger().info('Waiting for plan service...')
            return

        # ---- Call detect ----
        detect_req = Trigger.Request()
        self.get_logger().info('Calling detect service...')
        future = self.detect_client.call_async(detect_req)
        future.add_done_callback(self.detect_callback)

        self.pipeline_done = True  # prevent repeated calls

    def detect_callback(self, future):
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().error(f'Detect service call failed: {e}')
            return

        if not response.success:
            self.get_logger().warn(
                f'Detection failed: {response.message}')
            return

        self.get_logger().info(
            'Detection succeeded → calling planner')

        # ---- Call plan ----
        # plan_req = Trigger.Request()
        # future = self.plan_client.call_async(plan_req)
        # future.add_done_callback(self.plan_callback)

    def plan_callback(self, future):
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().error(f'Plan service call failed: {e}')
            return

        if response.success:
            self.get_logger().info(
                f'Planning succeeded with arm: {response.message}')
        else:
            self.get_logger().warn('Planning failed')


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
