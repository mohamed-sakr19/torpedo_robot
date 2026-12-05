import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import String

HELP = """
Keyboard teleop
---------------
  w : forward        s : backward
  a : turn left      d : turn right
  space : STOP
(the robot keeps moving until you press another key)
"""


class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_node')

        self.declare_parameter('input_mode', 'keyboard')   # 'keyboard' or 'joy'
        self.declare_parameter('linear_speed', 0.6)
        self.declare_parameter('angular_speed', 0.5)
        self.declare_parameter('axis_forward', 1)           # PS4 left stick Y
        self.declare_parameter('axis_turn', 3)              # PS4 right stick X
        self.declare_parameter('deadzone', 0.1)
        self.declare_parameter('estop_button', 1)           # PS4 circle

        self.mode = self.get_parameter('input_mode').value
        self.lin_speed = self.get_parameter('linear_speed').value
        self.ang_speed = self.get_parameter('angular_speed').value
        self.axis_fwd = self.get_parameter('axis_forward').value
        self.axis_turn = self.get_parameter('axis_turn').value
        self.deadzone = self.get_parameter('deadzone').value
        self.estop_btn = self.get_parameter('estop_button').value

        self.lin = 0.0
        self.ang = 0.0
        self.last_joy_time = self.get_clock().now()
        self.old_term = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.dir_pub = self.create_publisher(String, '/motion_direction', 10)

        if self.mode == 'joy':
            self.create_subscription(Joy, '/joy', self.joy_callback, 10)
            self.get_logger().info('Teleop in JOYSTICK mode')
        else:
            self.old_term = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            print(HELP)

        self.create_timer(0.05, self.timer_callback)   # 20 Hz

    # ---------- keyboard ----------
    def read_keys(self):
        while select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1).lower()
            if key == 'w':
                self.lin, self.ang = self.lin_speed, 0.0
            elif key == 's':
                self.lin, self.ang = -self.lin_speed, 0.0
            elif key == 'a':
                self.lin, self.ang = 0.0, self.ang_speed
            elif key == 'd':
                self.lin, self.ang = 0.0, -self.ang_speed
            elif key == ' ':
                self.lin, self.ang = 0.0, 0.0

    # ---------- joystick ----------
    def joy_callback(self, msg):
        self.last_joy_time = self.get_clock().now()

        if len(msg.buttons) > self.estop_btn and msg.buttons[self.estop_btn]:
            self.lin, self.ang = 0.0, 0.0
            return

        fwd = msg.axes[self.axis_fwd] if len(msg.axes) > self.axis_fwd else 0.0
        turn = msg.axes[self.axis_turn] if len(msg.axes) > self.axis_turn else 0.0

        if abs(fwd) < self.deadzone:
            fwd = 0.0
        if abs(turn) < self.deadzone:
            turn = 0.0

        self.lin = fwd * self.lin_speed
        self.ang = turn * self.ang_speed

    # ---------- main loop ----------
    def timer_callback(self):
        if self.mode == 'joy':
            age = (self.get_clock().now() - self.last_joy_time).nanoseconds / 1e9
            if age > 0.5:
                self.lin, self.ang = 0.0, 0.0
        else:
            self.read_keys()

        cmd = Twist()
        cmd.linear.x = self.lin
        cmd.angular.z = self.ang
        self.cmd_pub.publish(cmd)

        direction = String()
        direction.data = self.direction_label()
        self.dir_pub.publish(direction)

    def direction_label(self):
        parts = []
        if self.lin > 0.01:
            parts.append('FORWARD')
        elif self.lin < -0.01:
            parts.append('BACKWARD')
        if self.ang > 0.01:
            parts.append('LEFT')
        elif self.ang < -0.01:
            parts.append('RIGHT')
        return '-'.join(parts) if parts else 'STOPPED'

    def shutdown(self):
        if rclpy.ok():                                     # only publish if ROS is still running
            self.cmd_pub.publish(Twist())                  # zero command
        if self.old_term is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_term)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
