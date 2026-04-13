import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import Twist

class MyRobotController(Node):

    def __init__(self):
        super().__init__('my_robot_controller')

        # Subscriber
        self.subscription = self.create_subscription(
            Detection2DArray,
            '/oak/nn/detections',
            self.detection_callback,
            10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.linear_speed = 0.2
        self.person_detected = False

        self.get_logger().info("Controller iniciado")

    def detection_callback(self, msg):
        encontrou_objeto = False

        for detection in msg.detections:

            if len(detection.results) == 0:
                continue

            result = detection.results[0]

            try:
                label = result.hypothesis.class_id
                score = result.hypothesis.score
            except:
                self.get_logger().warn("Erro ao acessar dados da detecção")
                continue

            
            self.get_logger().info(f"Label: {label}, Score: {score:.2f}")

            
            if score > 0.4 and int(label) == 15:
                encontrou_objeto = True
                break

        self.person_detected = encontrou_objeto
        self.control_robot()

    def control_robot(self):
        cmd = Twist()

        if self.person_detected:
            self.get_logger().info("PARANDO ")
            cmd.linear.x = 0.0
        else:
            self.get_logger().info("ANDANDO ")
            cmd.linear.x = self.linear_speed

        self.cmd_pub.publish(cmd)

    def image_callback(self, msg):
        self.get_logger().info(f"largura:{msg.width}, Altura:{msg.height}")

def main(args=None):
    rclpy.init(args=args)
    node = MyRobotController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()