import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial

class SabertoothNode(Node):
    def __init__(self):
        super().__init__('sabertooth_controller')
        
        # Configura UART
        self.ser = serial.Serial('/dev/serial0', baudrate=9600, timeout=1)
        self.sabertooth_address = 128

        # Assina o tópico cmd_vel
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.listener_callback,
            10
        )

        # Parâmetros físicos do robô
        self.wheel_base = 0.55   # distância entre lados da base (m)
        self.max_speed_cmd = 100 # valor máximo para Sabertooth (0-127)
        self.turn_factor = 2   # reduz rotação para evitar derrapagem

    def send_packet(self, address, command, value):
        checksum = (address + command + value) & 0x7F
        packet = bytes([address, command, value, checksum])
        self.ser.write(packet)

    def listener_callback(self, msg):
        # Conversão Twist → velocidades diferenciais
        linear_speed = msg.linear.x
        # print(f"Linear Speed: {linear_speed}")
        self.get_logger().info(f"Linear Speed: {linear_speed}")
        angular_speed = -msg.angular.z

        v_left  = linear_speed - (angular_speed * self.turn_factor * self.wheel_base / 2.0)
        v_right = linear_speed + (angular_speed * self.turn_factor * self.wheel_base / 2.0)

        # Normalização para faixa -max → +max
        left_cmd  = int(max(min(v_left  * self.max_speed_cmd, self.max_speed_cmd), -self.max_speed_cmd))
        right_cmd = int(max(min(v_right * self.max_speed_cmd, self.max_speed_cmd), -self.max_speed_cmd))

        # Envia para Sabertooth
        if left_cmd >= 0:
            self.send_packet(self.sabertooth_address, 0, left_cmd)
        else:
            self.send_packet(self.sabertooth_address, 1, abs(left_cmd))

        if right_cmd >= 0:
            self.send_packet(self.sabertooth_address, 5, right_cmd)
        else:
            self.send_packet(self.sabertooth_address, 4, abs(right_cmd))

def main(args=None):
    rclpy.init(args=args)
    controller = SabertoothNode()

    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.ser.close()
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
