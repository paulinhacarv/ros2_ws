"""
Nó ROS2 que lê a serial do Arduino (receptor RC) e publica:
  /radio_control/cmd_vel  — Twist com linear.x e angular.z normalizados
  /mux/select             — String com o nome do modo sempre que ele muda
  /robot_enabled          — Bool com o estado do switch de ativação (segurança)

Protocolo esperado do Arduino (uma linha por frame, 20 Hz):
  $RC,<linear_x>,<angular_z>,<mode>,<enabled>

  linear_x / angular_z : float -1.0 .. 1.0
  mode    : 0=radio_control | 1=follower | 2=autonomous | 3=return_base
  enabled : 0=travado | 1=liberado
"""

import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
import serial

# Mapeamento do inteiro de modo (Arduino) → nome da fonte no mux
MODE_MAP = {
    0: 'radio_control',
    1: 'follower',
    2: 'nav',
    3: 'gps',
}


class RadioControlNode(Node):

    def __init__(self):
        super().__init__('radio_control_node')

        # Parâmetros configuráveis sem recompilar
        self.declare_parameter('port',     '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)

        port     = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value

        self.cmd_vel_pub  = self.create_publisher(Twist,  '/radio_control/cmd_vel', 10)
        self.mux_pub      = self.create_publisher(String, '/mux/select', 10)
        self.enabled_pub  = self.create_publisher(Bool,   '/robot_enabled', 10)

        try:
            self.ser = serial.Serial(port, baudrate, timeout=1)
        except serial.SerialException as e:
            self.get_logger().error(f'Não foi possível abrir {port}: {e}')
            raise

        # -1 força publicação do modo na primeira mensagem recebida
        self.current_mode = -1

        # Leitura serial em thread separada para não bloquear o executor ROS
        self.running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(f'radio_control_node iniciado em {port} @ {baudrate} baud')

    # ── Thread de leitura serial ─────────────────────────────────────

    def _read_loop(self):
        while self.running and rclpy.ok():
            try:
                raw = self.ser.readline()
                line = raw.decode('utf-8', errors='replace').strip()
                if line.startswith('$RC,'):
                    self._parse_and_publish(line)
            except serial.SerialException as e:
                self.get_logger().error(f'Erro serial: {e}')
                break
            except Exception as e:
                self.get_logger().warn(f'Erro inesperado na leitura: {e}')

    # ── Parse e publicação ───────────────────────────────────────────

    def _parse_and_publish(self, line: str):
        """
        Interpreta uma linha $RC e publica cmd_vel + mux/select.
        Descarta silenciosamente mensagens malformadas.
        """
        try:
            parts = line[4:].split(',')   # remove '$RC,' e divide
            if len(parts) != 4:
                return

            linear_x  = float(parts[0])
            angular_z = float(parts[1])
            mode      = int(parts[2])
            enabled   = bool(int(parts[3]))

        except (ValueError, IndexError):
            self.get_logger().warn(f'Mensagem inválida ignorada: "{line}"')
            return

        # Publica o estado do switch de ativação a cada frame para que o
        # cmd_vel_mux possa zerar /cmd_vel independente da fonte ativa
        enabled_msg = Bool()
        enabled_msg.data = enabled
        self.enabled_pub.publish(enabled_msg)

        # Publica velocidade (Arduino já zera quando travado, mas
        # reforçamos aqui caso haja dessincronismo entre pacotes)
        twist = Twist()
        if enabled:
            twist.linear.x  = linear_x
            twist.angular.z = angular_z
        self.cmd_vel_pub.publish(twist)

        # Publica modo apenas quando muda para não inundar /mux/select
        if mode != self.current_mode:
            self.current_mode = mode
            mode_name = MODE_MAP.get(mode, 'radio_control')
            msg = String()
            msg.data = mode_name
            self.mux_pub.publish(msg)
            self.get_logger().info(f'Modo RC alterado para: "{mode_name}"')

    # ── Limpeza ──────────────────────────────────────────────────────

    def destroy_node(self):
        self.running = False
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RadioControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
