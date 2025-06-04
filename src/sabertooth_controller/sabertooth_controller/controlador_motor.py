# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import Joy

# class JoySubscriber(Node):

#     def __init__(self):
#         # Inicia o nó com o nome 'joy_subscriber'
#         super().__init__('joy_subscriber')

#         # Cria o "assinante" (subscriber) para o tópico /joy
#         # O tipo da mensagem é Joy, e quando uma mensagem chegar,
#         # a função 'listener_callback' será chamada.
#         self.subscription = self.create_subscription(
#             Joy,
#             'joy',
#             self.listener_callback,
#             10)
#         self.subscription  # Evita aviso de variável não usada

#     def listener_callback(self, msg):
#         # Esta função é executada toda vez que uma nova mensagem chega no tópico /joy

#         # Os dados dos analógicos estão no array 'axes'
#         # Exemplo: O analógico esquerdo na vertical geralmente é o eixo 1
#         eixo_esquerdo_vertical = msg.axes[1] 

#         # Os dados dos botões estão no array 'buttons'
#         # Exemplo: O botão 'A' geralmente é o botão 0
#         botao_A_pressionado = msg.buttons[0]
#         botao_B_pressionado = msg.buttons[1]
#         botao_X_pressionado = msg.buttons[2]
#         botao_Y_pressionado = msg.buttons[3]

#         # Mostra no terminal os valores que lemos
#         self.get_logger().info(f'Analógico Esquerdo (Vertical): {eixo_esquerdo_vertical:.3f} | Botão A: {botao_A_pressionado} |
#          Botão B: {botao_B_pressionado} | Botão X: {botao_X_pressionado} | Botão Y: {botao_Y_pressionado}')

#         # --- AQUI VOCÊ COLOCA A SUA LÓGICA ---
#         # Por exemplo, se o botão A for pressionado, faça algo:
#     #    if botao_A_pressionado == 1:
#      #       self.get_logger().info('O BOTÃO A FOI PRESSIONADO! ACIONANDO O ROBÔ...')
#             # Aqui você publicaria em outro tópico para controlar o motor do robô, por exemplo.

# def main(int args=None):
#     rclpy.init(args=args)

#     joy_subscriber = JoySubscriber()

#     # Mantém o nó rodando para que ele continue ouvindo
#     rclpy.spin(joy_subscriber)

#     # Destrói o nó quando o programa é fechado
#     joy_subscriber.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()
