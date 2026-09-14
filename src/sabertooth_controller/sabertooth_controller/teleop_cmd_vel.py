import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import curses
import time

class TeleopCmdVel(Node):
    def __init__(self):
        super().__init__('teleop_cmd_vel')
        self.publisher_ = self.create_publisher(Twist, '/teleop/cmd_vel', 10)
        self.twist = Twist()

    def send_twist(self):
        self.publisher_.publish(self.twist)

def teleop_loop(stdscr, node):
    stdscr.nodelay(True)
    stdscr.clear()
    stdscr.addstr("W/A/S/D para mover, espaço para parar, Q para sair\n")

    while rclpy.ok():
        key = stdscr.getch()

        twist = Twist()  # Sempre começa zerado

        if key == ord('w'):
            twist.linear.x = 0.5
        elif key == ord('s'):
            twist.linear.x = -0.5
        elif key == ord('a'):
            twist.angular.z = -0.5
        elif key == ord('d'):
            twist.angular.z = 0.5
        elif key == ord('x'):
            twist.linear.x = 0.0
            twist.angular.z = 0.0
        elif key == ord(' '):
            twist.linear.x = 0.0
            twist.angular.z = 0.0
        elif key == ord('q'):
            break

        node.twist = twist
        node.send_twist()
        time.sleep(0.1)

def main():
    rclpy.init()
    node = TeleopCmdVel()
    try:
        curses.wrapper(teleop_loop, node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
