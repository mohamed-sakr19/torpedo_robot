import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')

        self.declare_parameter('source', 'test')   # 'test', a URL, or a camera index like '0'
        self.declare_parameter('fps', 15.0)
        self.source = str(self.get_parameter('source').value)
        fps = self.get_parameter('fps').value

        self.pub = self.create_publisher(Image, '/fpv/image_raw', 10)

        self.latest = None
        self.lock = threading.Lock()
        self.running = True
        self.tick = 0

        if self.source != 'test':
            self.thread = threading.Thread(target=self.grab_loop, daemon=True)
            self.thread.start()
        self.get_logger().info(f'Camera node started, source = {self.source}')

        self.create_timer(1.0 / fps, self.timer_callback)

    def grab_loop(self):
        src = int(self.source) if self.source.isdigit() else self.source
        cap = cv2.VideoCapture(src)
        while self.running:
            if not cap.isOpened():
                self.get_logger().warn('Cannot open camera, retrying in 2 s...')
                time.sleep(2.0)
                cap = cv2.VideoCapture(src)
                continue
            ok, frame = cap.read()
            if not ok:
                self.get_logger().warn('Frame read failed, reconnecting...')
                cap.release()
                time.sleep(1.0)
                cap = cv2.VideoCapture(src)
                continue
            with self.lock:
                self.latest = frame
        cap.release()

    def make_test_frame(self):
        frame = np.full((480, 640, 3), 40, dtype=np.uint8)
        x = 50 + (self.tick * 4) % 460
        cv2.rectangle(frame, (x, 200), (x + 80, 280), (0, 0, 255), -1)    # red (BGR order)
        cv2.rectangle(frame, (500, 60), (560, 120), (0, 255, 0), -1)      # green
        cv2.rectangle(frame, (60, 360), (120, 420), (255, 0, 0), -1)      # blue
        cv2.putText(frame, f'TEST FRAME {self.tick}', (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        return frame

    def timer_callback(self):
        if self.source == 'test':
            frame = self.make_test_frame()
            self.tick += 1
        else:
            with self.lock:
                frame = self.latest
                self.latest = None
            if frame is None:
                return

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'fpv_camera'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)

    def shutdown(self):
        self.running = False


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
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