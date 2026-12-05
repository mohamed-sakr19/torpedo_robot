import socket

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


class EspBridgeNode(Node):
    def __init__(self):
        super().__init__('esp_bridge_node')

        self.declare_parameter('esp_ip', '127.0.0.1')
        self.declare_parameter('esp_port', 4210)
        self.esp_addr = (
            self.get_parameter('esp_ip').value,
            self.get_parameter('esp_port').value,
        )

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

        self.left = 0
        self.right = 0
        self.last_cmd_time = self.get_clock().now()

        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.dist_pub = self.create_publisher(Float32, '/sensors/distance', 10)

        self.create_timer(0.05, self.send_timer)     # 20 Hz
        self.create_timer(0.02, self.receive_timer)  # 50 Hz

        self.get_logger().info(f'Bridge started, talking to {self.esp_addr}')

    def cmd_callback(self, msg):
        fwd = msg.linear.x
        turn = msg.angular.z
        left = (fwd - turn) * 255
        right = (fwd + turn) * 255
        self.left = int(max(-255, min(255, left)))
        self.right = int(max(-255, min(255, right)))
        self.last_cmd_time = self.get_clock().now()

    def send_timer(self):
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if age > 0.5:
            self.left = 0
            self.right = 0
        packet = f'M,{self.left},{self.right}'.encode()
        self.sock.sendto(packet, self.esp_addr)

    def receive_timer(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(64)
            except BlockingIOError:
                return
            parts = data.decode().strip().split(',')
            if len(parts) == 2 and parts[0] == 'S':
                try:
                    msg = Float32()
                    msg.data = float(parts[1])
                    self.dist_pub.publish(msg)
                except ValueError:
                    pass

    def stop_robot(self):
        self.sock.sendto(b'M,0,0', self.esp_addr)


def main(args=None):
    rclpy.init(args=args)
    node = EspBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()