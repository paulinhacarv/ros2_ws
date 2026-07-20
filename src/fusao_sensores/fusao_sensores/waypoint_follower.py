import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def yaw_from_quaternion(q):
    # yaw a partir do quaternion (assumindo robô só gira em Z, 2D)
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')

        # Lista de waypoints em X,Y (metros, no frame "map" -> mesmo frame de /odometry/global)
        self.declare_parameter('waypoints_x', [5.0, 5.0, 0.0])
        self.declare_parameter('waypoints_y', [0.0, 5.0, 0.0])
        self.declare_parameter('goal_tolerance', 0.5)      # metros
        self.declare_parameter('max_linear_speed', 0.3)    # m/s
        self.declare_parameter('max_angular_speed', 0.8)   # rad/s

        xs = self.get_parameter('waypoints_x').value
        ys = self.get_parameter('waypoints_y').value
        self.waypoints = list(zip(xs, ys))
        self.current_wp = 0

        self.goal_tol = self.get_parameter('goal_tolerance').value
        self.v_max = self.get_parameter('max_linear_speed').value
        self.w_max = self.get_parameter('max_angular_speed').value

        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.pose_recebida = False

        self.create_subscription(Odometry, '/odometry/global', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.1, self.control_loop)  # 10 Hz

        self.get_logger().info(f'Waypoint follower iniciado com {len(self.waypoints)} pontos.')

    def odom_callback(self, msg: Odometry):
        self.pose_x = msg.pose.pose.position.x
        self.pose_y = msg.pose.pose.position.y
        self.pose_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose_recebida = True

    def control_loop(self):
        if not self.pose_recebida:
            return  # ainda não recebeu nenhuma pose fundida

        if self.current_wp >= len(self.waypoints):
            self.cmd_pub.publish(Twist())  # já chegou em todos, para o robô
            return

        gx, gy = self.waypoints[self.current_wp]
        dx = gx - self.pose_x
        dy = gy - self.pose_y
        distancia = math.hypot(dx, dy)

        if distancia < self.goal_tol:
            self.get_logger().info(f'Waypoint {self.current_wp} alcançado.')
            self.current_wp += 1
            return

        heading_desejado = math.atan2(dy, dx)
        erro_yaw = heading_desejado - self.pose_yaw
        erro_yaw = math.atan2(math.sin(erro_yaw), math.cos(erro_yaw))  # normaliza [-pi, pi]

        cmd = Twist()
        # Se o erro de orientação for grande, gira antes de andar pra frente
        if abs(erro_yaw) > 0.3:
            cmd.linear.x = 0.0
        else:
            cmd.linear.x = min(self.v_max, distancia * 0.5)

        cmd.angular.z = max(-self.w_max, min(self.w_max, erro_yaw * 1.5))
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()