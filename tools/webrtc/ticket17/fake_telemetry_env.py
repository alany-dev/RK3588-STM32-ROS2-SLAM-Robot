import math, sys, time
import rclpy


def parse_map_to_odom(argv):
    # Default stays identity for ticket 17; `--map-to-odom=x,y,yaw` lets ticket
    # 18 exercise local-costmap click conversion with a non-identity transform.
    value = '0,0,0'
    for index, arg in enumerate(argv):
        if arg == '--map-to-odom' and index + 1 < len(argv):
            value = argv[index + 1]
        elif arg.startswith('--map-to-odom='):
            value = arg.split('=', 1)[1]
    try:
        x, y, yaw = (float(part) for part in value.split(','))
    except (ValueError, TypeError):
        x, y, yaw = 0.0, 0.0, 0.0
    return x, y, yaw
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped, PolygonStamped, Point32
from sensor_msgs.msg import BatteryState
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

class FakeEnv(Node):
    def __init__(self):
        super().__init__('t17_fake_env')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.local_pub = self.create_publisher(OccupancyGrid, '/local_costmap/costmap', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.footprint_pub = self.create_publisher(PolygonStamped, '/local_costmap/published_footprint', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        map_x, map_y, map_yaw = parse_map_to_odom(sys.argv)
        tf.transform.translation.x = map_x
        tf.transform.translation.y = map_y
        tf.transform.rotation.z = math.sin(map_yaw / 2.0)
        tf.transform.rotation.w = math.cos(map_yaw / 2.0)
        self.tf_broadcaster.sendTransform(tf)
        self.start = time.monotonic()
        self.publish_global_map()
        self.create_timer(0.05, self.on_odom)
        self.create_timer(0.5, self.on_local_map)
        self.create_timer(1.0, self.on_vectors)
        self.create_timer(5.0, self.on_battery)
        self.create_timer(1.5, self.on_goal_once)
        # ticket 18 gating starts from an idle nav state; --no-goal-pose keeps
        # the RViz goal echo out of telemetry until the Web goal is sent.
        self.goal_sent = '--no-goal-pose' in sys.argv

    def stamp(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()

    def publish_global_map(self):
        grid = OccupancyGrid()
        self.stamp(grid)
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.05
        grid.info.width = 100
        grid.info.height = 80
        grid.info.origin.position.x = -2.5
        grid.info.origin.position.y = -2.0
        grid.info.origin.orientation.w = 1.0
        data = []
        for y in range(grid.info.height):
            for x in range(grid.info.width):
                world_x = -2.5 + (x + 0.5) * 0.05
                world_y = -2.0 + (y + 0.5) * 0.05
                value = 0 if abs(world_x) < 2.3 and abs(world_y) < 1.8 else 100
                if ((x // 10) + (y // 10)) % 2 == 0 and 20 < x < 80 and 15 < y < 65:
                    value = -1
                if x in (30, 31) and 20 <= y <= 60:
                    value = 100
                data.append(int(value))
        grid.data = data
        self.map_pub.publish(grid)

    def on_odom(self):
        now = time.monotonic() - self.start
        x = 0.5 + 0.08 * math.sin(now * 0.4)
        y = 0.3 + 0.04 * math.sin(now * 0.3)
        yaw = 0.15 * math.sin(now * 0.2)
        msg = Odometry()
        self.stamp(msg)
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.angular.z = 0.0
        self.odom_pub.publish(msg)
        self.pose_xy = (x, y)

    def on_local_map(self):
        now = time.monotonic() - self.start
        grid = OccupancyGrid()
        self.stamp(grid)
        grid.header.frame_id = 'odom'
        grid.info.resolution = 0.05
        grid.info.width = 60
        grid.info.height = 60
        grid.info.origin.position.x = -1.5
        grid.info.origin.position.y = -1.5
        grid.info.origin.orientation.w = 1.0
        obs_x = int((0.7 + 0.1 * math.sin(now * 0.7) + 1.5) / 0.05)
        data = []
        for y in range(60):
            for x in range(60):
                dx = x - 30
                dy = y - 30
                r = math.sqrt(dx * dx + dy * dy)
                value = -1
                if r < 16:
                    value = 80 if r > 7 else 100
                if abs(x - obs_x) < 3 and abs(y - 30) < 3:
                    value = 100
                data.append(int(value))
        grid.data = data
        self.local_pub.publish(grid)

    def on_vectors(self):
        path = Path()
        self.stamp(path)
        path.header.frame_id = 'map'
        pts = [(-0.8, -0.8), (-0.3, -0.2), (0.2, 0.1), (0.8, 0.5), (1.4, 1.0)]
        for px, py in pts:
            pose = PoseStamped()
            self.stamp(pose)
            pose.header.frame_id = 'map'
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.plan_pub.publish(path)
        footprint = PolygonStamped()
        self.stamp(footprint)
        footprint.header.frame_id = 'odom'
        x, y = getattr(self, 'pose_xy', (0.5, 0.3))
        for dx, dy in ((0.18, 0.10), (0.18, -0.10), (-0.18, -0.10), (-0.18, 0.10)):
            point = Point32()
            point.x = x + dx
            point.y = y + dy
            footprint.polygon.points.append(point)
        self.footprint_pub.publish(footprint)

    def on_battery(self):
        msg = BatteryState()
        self.stamp(msg)
        msg.percentage = 0.87
        msg.voltage = 25.2
        msg.present = True
        self.battery_pub.publish(msg)

    def on_goal_once(self):
        if self.goal_sent:
            return
        self.goal_sent = True
        goal = PoseStamped()
        self.stamp(goal)
        goal.header.frame_id = 'map'
        goal.pose.position.x = 1.4
        goal.pose.position.y = 1.0
        goal.pose.orientation.z = math.sin(0.5)
        goal.pose.orientation.w = math.cos(0.5)
        self.goal_pub.publish(goal)

def main():
    rclpy.init()
    rclpy.spin(FakeEnv())

if __name__ == '__main__':
    main()