"""loc_error - ошибка локализации.

Читает /localization_pose (оценка положения на карте) и /sim/ground_truth
(истинная поза), раз в секунду публикует расстояние между ними
(Float32, метры) в /loc_error.

Топик /sim/ground_truth есть только в симуляции. Системы координат разные:
поза на карте отсчитывается от начала карты, истина - от начала мира,
сдвиг между началами задаётся параметрами offset_x и offset_y.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


class LocError(Node):
    def __init__(self):
        super().__init__("loc_error")

        self.declare_parameter("offset_x", 1.0)
        self.declare_parameter("offset_y", 1.0)
        self.off_x = float(self.get_parameter("offset_x").value)
        self.off_y = float(self.get_parameter("offset_y").value)

        self.loc_xy = None
        self.truth_xy = None

        self.loc_sub = self.create_subscription(
            PoseWithCovarianceStamped, "/localization_pose", self.on_loc, 10
        )
        self.truth_sub = self.create_subscription(
            Odometry, "/sim/ground_truth", self.on_truth, 10
        )
        self.error_pub = self.create_publisher(Float32, "/loc_error", 10)

        self.timer = self.create_timer(1.0, self.report)
        self.get_logger().info("loc_error запущен, ожидание позы и истины")

    def on_loc(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.loc_xy = (p.x, p.y)

    def on_truth(self, msg: Odometry):
        p = msg.pose.pose.position
        self.truth_xy = (p.x - self.off_x, p.y - self.off_y)

    def report(self):
        if self.loc_xy is None or self.truth_xy is None:
            return

        dx = self.truth_xy[0] - self.loc_xy[0]
        dy = self.truth_xy[1] - self.loc_xy[1]
        error = math.hypot(dx, dy)

        out = Float32()
        out.data = float(error)
        self.error_pub.publish(out)
        self.get_logger().info(f"ошибка локализации: {error:.3f} м")


def main():
    rclpy.init()
    node = LocError()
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
