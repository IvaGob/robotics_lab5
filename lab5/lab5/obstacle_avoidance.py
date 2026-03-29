"""Obstacle avoidance - Artificial Potential Fields."""
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data

def euler_from_quaternion(x, y, z, w):
    """Конвертує кватерніон у кут рискання (yaw)."""
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)

class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__("obstacle_avoidance")

        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("goal_x", 3.0)
        self.declare_parameter("goal_y", 3.0)

        scan_topic = self.get_parameter("scan_topic").value
        odom_topic = self.get_parameter("odom_topic").value
        cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        
        self.goal_x = self.get_parameter("goal_x").value
        self.goal_y = self.get_parameter("goal_y").value

        # Параметри потенційного поля
        self.k_att = 1.0       # Коефіцієнт притягання до цілі
        self.k_rep = 0.5       # Коефіцієнт відштовхування від перешкод
        self.d_safe = 1.0      # Дистанція, на якій перешкоди починають діяти (метри)
        self.goal_tolerance = 0.1 # Похибка досягнення цілі

        # Стан робота
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.scan_msg = None

        # Підписки та публікації
        self.create_subscription(LaserScan, scan_topic, self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(TwistStamped, cmd_vel_topic, 10)
        
        # Таймер для циклу управління (10 Гц)
        self.timer = self.create_timer(0.1, self.control_loop)

    def scan_callback(self, msg: LaserScan):
        self.scan_msg = msg

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

    def control_loop(self):
        if self.scan_msg is None:
            return # Чекаємо на перші дані лідара
        self.get_logger().info(f"Рухаюсь до цілі! Поточна позиція: x={self.x:.2f}, y={self.y:.2f}", throttle_duration_sec=1.0)

        # 1. Перевірка досягнення цілі
        dist_to_goal = math.hypot(self.goal_x - self.x, self.goal_y - self.y)
        if dist_to_goal < self.goal_tolerance:
            self.stop_robot()
            self.get_logger().info("Goal reached! Завершую роботу алгоритму.")
            
            # Ця команда перерве rclpy.spin() у функції main
            raise SystemExit

        # 2. Розрахунок притягальної сили (Attractive Force)
        f_att_x = self.k_att * (self.goal_x - self.x)
        f_att_y = self.k_att * (self.goal_y - self.y)

        # 3. Розрахунок відштовхувальної сили (Repulsive Force)
        f_rep_x = 0.0
        f_rep_y = 0.0
        
        angle_min = self.scan_msg.angle_min
        angle_increment = self.scan_msg.angle_increment

        for i, r in enumerate(self.scan_msg.ranges):
            # Ігноруємо невалідні дані (0.0 або inf) та перешкоди за межами d_safe
            if r > 0.0 and r < self.d_safe:
                # Глобальний кут променя: кут робота + кут променя відносно робота
                ray_angle = self.yaw + (angle_min + i * angle_increment)
                
                # Сила відштовхування (чим ближче, тим сильніше)
                rep_mag = self.k_rep * ((1.0 / r) - (1.0 / self.d_safe)) * (1.0 / (r * r))
                
                # Вектор сили спрямований ВІД перешкоди (додаємо pi)
                f_rep_x += rep_mag * math.cos(ray_angle + math.pi)
                f_rep_y += rep_mag * math.sin(ray_angle + math.pi)

        # 4. Результуючий вектор
        f_total_x = f_att_x + f_rep_x
        f_total_y = f_att_y + f_rep_y

        # 5. Перетворення вектора у швидкості для диференціального приводу
        desired_yaw = math.atan2(f_total_y, f_total_x)
        
        # Обчислення похибки кута (нормалізація до [-pi, pi])
        yaw_error = math.atan2(math.sin(desired_yaw - self.yaw), math.cos(desired_yaw - self.yaw))
        
        # Створюємо повідомлення з часовою міткою
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        
        # Кутова швидкість
        cmd.twist.angular.z = max(-1.0, min(1.0, 2.0 * yaw_error))
        
        # Лінійна швидкість
        speed_mag = math.hypot(f_total_x, f_total_y)
        cmd.twist.linear.x = min(0.3, speed_mag) * max(0.0, math.cos(yaw_error))

        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = 0.0
        cmd.twist.angular.z = 0.0
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_robot() # Зупиняємо робота при закритті ноди
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()