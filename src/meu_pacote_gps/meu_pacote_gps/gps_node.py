import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import serial
import pynmea2

class GPSNode(Node):
    def __init__(self):
        super().__init__('gps_node')

        # Publicador no tópico /gps/fix
        self.publisher_ = self.create_publisher(NavSatFix, '/gps/fix', 10)

        # Porta serial do GPS
        self.gps_serial = serial.Serial("/dev/ttyTHS1", baudrate=9600, timeout=1)

        self.get_logger().info("Esperando fix do GPS...")

        # Timer para ler GPS a cada 1 segundo
        self.timer = self.create_timer(1.0, self.read_gps)

    def read_gps(self):
        try:
            line = self.gps_serial.readline().decode("ascii", errors="replace").strip()

            if line.startswith("$GPGGA"):
                msg_nmea = pynmea2.parse(line)
                print(msg_nmea.timestamp)
                if msg_nmea.gps_qual and int(msg_nmea.gps_qual) > 0:
                    navsat_msg = NavSatFix()
                    navsat_msg.latitude = msg_nmea.latitude
                    navsat_msg.longitude = msg_nmea.longitude
                    navsat_msg.altitude = msg_nmea.altitude

                    # Publica no tópico
                    self.publisher_.publish(navsat_msg)

                    self.get_logger().info(
                        f"Fix: {msg_nmea.latitude}, {msg_nmea.longitude}, {msg_nmea.altitude}"
                    )
                else:
                    self.get_logger().warn("Sem fix... procurando satélites.")
                    #self.publisher_.publish(navsat_msg)

        except pynmea2.ParseError as e:
            self.get_logger().error(f"Parse error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = GPSNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
