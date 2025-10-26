# simple_pubsub.py
# ros2 run or execute within ROS2 workspace
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose

class SimpleNode(Node):
    def __init__(self):
        super().__init__('simple_node')
        self.pub = self.create_publisher(Pose, 'drone/pose', 10)
        self.create_subscription(Pose, 'drone/cmd_pose', self.on_cmd, 10)
        self.timer = self.create_timer(0.1, self.publish_pose)
        self.pose = Pose()
    def publish_pose(self):
        # publish current pose (example)
        self.pub.publish(self.pose)
    def on_cmd(self, msg):
        self.pose = msg

def main(args=None):
    rclpy.init(args=args)
    node = SimpleNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
