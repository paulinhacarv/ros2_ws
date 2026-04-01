import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist

class MyRobotController(Node):

    def __init__(self):
        super().__init__('my_robot_controller')

        # Subscriber das detecções
        self.subscription = self.create_subscription(
            Detection2DArray,
            '/oak/nn/detections',
            self.detection_callback,
            10)

        # Publisher de velocidade
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Parâmetros
        self.linear_speed = 0.2
        self.person_detected = False

        self.get_logger().info("Controller iniciado")

    def detection_callback(self, msg):
        encontrou_pessoa = False

        for detection in msg.detections:
            # pode mudar dependendo do modelo
            label = detection.results[0].id
            score = detection.results[0].score

            # Ajusta aqui se necessário
            if label == "15" and score > 0.5:
                encontrou_pessoa = True

        self.person_detected = encontrou_pessoa

        self.control_robot()

    def control_robot(self):
        cmd = Twist()

        if self.person_detected:
            self.get_logger().info("Pessoa detectada → PARANDO")
            cmd.linear.x = 0.0
        else:
            self.get_logger().info("Sem pessoa → ANDANDO")
            cmd.linear.x = self.linear_speed

        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = MyRobotController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()