"""closest_obstacle - расстояние и направление до ближайшего препятствия.

Читает /scan, находит луч с наименьшим конечным расстоянием и публикует
Float32MultiArray [расстояние в метрах, угол в градусах] в /closest_obstacle.
Угол задан в системе координат корпуса: 0 - по курсу, +90 - слева, -90 - справа.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

LIDAR_YAW = 1.57  # поворот системы координат lidar относительно base_link (robot.urdf)


class ClosestObstacle(Node):
    def __init__(self):
        super().__init__("closest_obstacle")

        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.scan_callback, 10
        )
        self.pub = self.create_publisher(Float32MultiArray, "/closest_obstacle", 10)

        self.last = None  # (расстояние, угол) из последнего скана, для журнала
        self.timer = self.create_timer(1.0, self.report)
        self.get_logger().info("closest_obstacle запущен, ожидание данных /scan")

    def scan_callback(self, msg: LaserScan):
        best_range = None
        best_index = None
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue  # пропуск луча или выход за пределы дальности
            if best_range is None or r < best_range:
                best_range = r
                best_index = i

        if best_range is None:
            return  # конечных измерений в скане нет

        ray_angle = msg.angle_min + best_index * msg.angle_increment
        body_angle = ray_angle + LIDAR_YAW
        body_angle = math.atan2(math.sin(body_angle), math.cos(body_angle))
        angle_deg = math.degrees(body_angle)

        out = Float32MultiArray()
        out.data = [float(best_range), float(angle_deg)]
        self.pub.publish(out)
        self.last = (best_range, angle_deg)

    def report(self):
        if self.last is None:
            return
        dist, ang = self.last
        self.get_logger().info(f"ближайшее препятствие: {dist:.2f} м, {ang:+.0f} град")


def main():
    rclpy.init()
    node = ClosestObstacle()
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
