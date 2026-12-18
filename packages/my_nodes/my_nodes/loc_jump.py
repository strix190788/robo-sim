"""loc_jump - сторож скачков оценённой позы.

Читает /localization_pose и сравнивает каждое сообщение с предыдущим.
Если поза сместилась больше чем на jump_threshold метров, публикует
строку с величиной скачка в /loc_jump и пишет предупреждение в журнал.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import String


class LocJump(Node):
    def __init__(self):
        super().__init__("loc_jump")

        self.declare_parameter("jump_threshold", 1.0)
        self.threshold = float(self.get_parameter("jump_threshold").value)

        self.prev_xy = None

        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, "/localization_pose", self.on_pose, 10
        )
        self.jump_pub = self.create_publisher(String, "/loc_jump", 10)

        self.get_logger().info(f"loc_jump запущен, порог {self.threshold:.1f} м")

    def on_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        xy = (p.x, p.y)

        if self.prev_xy is not None:
            jump = math.hypot(xy[0] - self.prev_xy[0], xy[1] - self.prev_xy[1])
            if jump > self.threshold:
                report = String()
                report.data = f"скачок позы {jump:.2f} м"
                self.jump_pub.publish(report)
                self.get_logger().warn(report.data)

        self.prev_xy = xy


def main():
    rclpy.init()
    node = LocJump()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
