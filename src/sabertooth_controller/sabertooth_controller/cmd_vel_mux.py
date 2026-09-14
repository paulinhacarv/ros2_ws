import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool

# Fontes disponíveis para seleção via /mux/select
SOURCES = ['teleop', 'nav', 'gps', 'follower', 'radio_control']

# Mapeamento nome → tópico de entrada de cada fonte
TOPICS = {
    'teleop':         '/teleop/cmd_vel',
    'nav':            '/nav/cmd_vel',
    'gps':            '/gps/cmd_vel',
    'follower':       '/follower/cmd_vel',
    'radio_control':  '/radio_control/cmd_vel',
}

class CmdVelMux(Node):
    """
    Multiplexador de cmd_vel.

    Escuta um tópico de cada fonte e encaminha apenas a mensagem
    da fonte ativa para /cmd_vel. A fonte ativa é trocada publicando
    um std_msgs/String em /mux/select com o nome da fonte desejada.
    """

    def __init__(self):
        super().__init__('cmd_vel_mux')

        # Fonte padrão ao iniciar o nó
        self.active_source = 'radio_control'

        # True = movimento liberado; padrão True para não travar testes locais
        # sem o radio_control_node em execução
        self.enabled = True

        # Publica o comando escolhido para o controlador de motores
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        # Recebe o nome da fonte que deve estar ativa
        self.create_subscription(String, '/mux/select', self.select_callback, 10)

        # Recebe o estado do switch de ativação vindo do radio_control_node
        self.create_subscription(Bool, '/robot_enabled', self.enabled_callback, 10)

        # Cria um subscriber para cada fonte registrada em TOPICS
        for source, topic in TOPICS.items():
            # O default s=source captura o valor da variável no loop
            self.create_subscription(
                Twist,
                topic,
                lambda msg, s=source: self.forward(msg, s),
                10,
            )

        self.get_logger().info(
            f'cmd_vel_mux iniciado. Fonte ativa: "{self.active_source}". '
            f'Fontes disponíveis: {SOURCES}'
        )

    def select_callback(self, msg):
        """Troca a fonte ativa se o nome recebido for válido."""
        if msg.data in SOURCES:
            self.active_source = msg.data
            self.get_logger().info(f'Fonte alterada para: "{self.active_source}"')
        else:
            self.get_logger().warn(
                f'Fonte desconhecida: "{msg.data}". Opções válidas: {SOURCES}'
            )

    def enabled_callback(self, msg):
        """Atualiza o estado de ativação e loga a transição."""
        if msg.data != self.enabled:
            self.enabled = msg.data
            state = 'LIBERADO' if self.enabled else 'TRAVADO'
            self.get_logger().info(f'Deslocamento {state}')

    def forward(self, msg, source):
        """Encaminha para /cmd_vel se a fonte for a ativa; publica zero se travado."""
        if source == self.active_source:
            self.publisher.publish(msg if self.enabled else Twist())


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
