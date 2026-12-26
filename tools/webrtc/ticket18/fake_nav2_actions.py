# Fake Nav2 action servers for the ticket 18 Web console acceptance.
# Serves navigate_to_pose and navigate_through_poses, keeps goals executing
# until canceled (or 90 s), and emits NavigateThroughPoses feedback so the
# current-waypoint echo can be observed.
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from nav2_msgs.action import NavigateThroughPoses, NavigateToPose


class FakeNav2Actions(Node):
    def __init__(self):
        super().__init__('t18_fake_nav2_actions')
        group = ReentrantCallbackGroup()
        self.pose_server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose',
            execute_callback=self.execute_pose,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=group)
        self.through_server = ActionServer(
            self, NavigateThroughPoses, 'navigate_through_poses',
            execute_callback=self.execute_through,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=group)
        self.get_logger().info('fake Nav2 action servers ready')

    def on_goal(self, request):
        self.get_logger().info('goal request accepted')
        return GoalResponse.ACCEPT

    def on_cancel(self, goal_handle):
        self.get_logger().info('cancel requested')
        return CancelResponse.ACCEPT

    def run_goal(self, goal_handle, action_type, feedback_factory=None):
        # Sync execute callback: MultiThreadedExecutor + a reentrant callback
        # group still process cancel requests while this thread loops.
        result = action_type.Result()
        start = time.monotonic()
        feedback_sent = False
        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return result
                elapsed = time.monotonic() - start
                if feedback_factory is not None and not feedback_sent and elapsed >= 0.6:
                    feedback_sent = True
                    feedback = feedback_factory()
                    if feedback is not None:
                        goal_handle.publish_feedback(feedback)
                if elapsed >= 90.0:
                    goal_handle.succeed()
                    return result
                time.sleep(0.05)
        except Exception as error:
            self.get_logger().error(f'fake goal failed: {error}')
        goal_handle.abort()
        return result

    def execute_pose(self, goal_handle):
        self.get_logger().info('executing navigate_to_pose')
        return self.run_goal(goal_handle, NavigateToPose)

    def execute_through(self, goal_handle):
        total = len(goal_handle.request.poses)
        self.get_logger().info(f'executing navigate_through_poses ({total} poses)')

        def make_feedback():
            feedback = NavigateThroughPoses.Feedback()
            feedback.number_of_poses_remaining = max(0, total - 1)
            return feedback

        return self.run_goal(goal_handle, NavigateThroughPoses, make_feedback)


def main():
    rclpy.init()
    node = FakeNav2Actions()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
