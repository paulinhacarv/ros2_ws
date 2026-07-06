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
        self.person_detected = True

        self.get_logger().info("Controller iniciado")

 

        #parametros da imagem 
        self.image_wedth = 280 #largura da imagem
        self.center_tolerance = 40  #Margem de erro para a pessoa continuar o centro
        self.angular_gain = 0.004  # o quanto ele vai girar
        self.linear_gain = 0.005

        self.target_size = 150 #Tamanho maximo que a bbox pode ter para nao parar
        self.size_tolerance = 5 #margem de erro dessa tamanho

    def detection_callback(self, msg):
        encontrou_objeto = False
        self.person_x = None  #posicao da pessoa e relacao ao eixo x
        self.person_size = None #tamanho da bbox da pessoa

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
                self.person_x = detection.bbox.center.position.x
                self.person_size = detection.bbox.size_x
                break

        self.person_detected = encontrou_objeto
        self.control_robot()

    def control_robot(self):
        cmd = Twist()
       
        if self.person_detected and self.person_x is not None and self.person_size is not None:
            image_center = self.image_wedth/2
            error = self.person_x - image_center

            self.get_logger().info(f"Erro:{error}")
            
            erro_dist = self.target_size - self.person_size

         #   if erro_dist <= 0:
          #      cmd.linear.x = 0.0
           #     cmd.angular.z = 0.0
            
 #           else:
#
 #               if abs(error) > self.center_tolerance:
  #                  cmd.angular.z = self.angular_gain * error
   #                 cmd.linear.x = 0.0
    #                self.get_logger().info("Centralizando")
                    

      #          else:
       #             cmd.linear.x = self.linear_speed
        #            cmd.angular.z = 0.0
         #           self.get_logger().info("ANDANDO ")

            cmd.angular.z = - self.angular_gain * error

            cmd.linear.x = self.linear_gain * erro_dist

            cmd.linear.x = max(min(cmd.linear.x,0.25),0.0)
            cmd.angular.z = max(min(cmd.angular.z,0.6),-0.6)

        else:
            self.get_logger().info("PARANDO ")
            cmd.linear.x = 0.0
            cmd.linear.z = 0.0

        self.cmd_pub.publish(cmd)

  

def main(args=None):
    rclpy.init(args=args)
    node = MyRobotController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()