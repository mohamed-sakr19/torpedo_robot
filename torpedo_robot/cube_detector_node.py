import json

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

# HSV ranges (OpenCV scale: H 0-179, S 0-255, V 0-255). Tune these with real cubes.
COLOR_RANGES = {
    'red': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    'green': [((40, 80, 70), (85, 255, 255))],
    'blue': [((100, 120, 70), (130, 255, 255))],
    'yellow': [((20, 100, 100), (35, 255, 255))],
}
DRAW_COLORS = {          # BGR colors used to draw the boxes
    'red': (0, 0, 255),
    'green': (0, 255, 0),
    'blue': (255, 0, 0),
    'yellow': (0, 255, 255),
}


class CubeDetectorNode(Node):
    def __init__(self):
        super().__init__('cube_detector_node')
        self.declare_parameter('min_area', 800)
        self.min_area = int(self.get_parameter('min_area').value)
        self.kernel = np.ones((5, 5), np.uint8)

        self.create_subscription(Image, '/fpv/image_raw', self.on_image, 1)
        self.det_pub = self.create_publisher(String, '/cube/detection', 10)
        self.img_pub = self.create_publisher(Image, '/cube/image_annotated', 1)
        self.get_logger().info(f'Cube detector started, min_area = {self.min_area}')

    def find_color(self, hsv, name):
        ranges = COLOR_RANGES[name]
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low, dtype=np.uint8),
                                np.array(high, dtype=np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        found = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            aspect = w / h
            extent = area / (w * h)
            if not (0.5 < aspect < 2.0) or extent < 0.6:
                continue                      # not square-ish / not a filled shape
            found.append((x, y, w, h, int(area)))
        return found

    def on_image(self, msg):
        if msg.encoding != 'bgr8':
            return
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3).copy()
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        detections = []
        third = msg.width / 3.0
        for name in COLOR_RANGES:
            for (x, y, w, h, area) in self.find_color(hsv, name):
                cx = x + w // 2
                if cx < third:
                    position = 'LEFT'
                elif cx < 2 * third:
                    position = 'CENTER'
                else:
                    position = 'RIGHT'
                detections.append({'color': name, 'x': cx, 'y': y + h // 2,
                                   'area': area, 'position': position})
                cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 255, 255), 4)
                cv2.rectangle(frame, (x, y), (x + w, y + h), DRAW_COLORS[name], 2)
                cv2.putText(frame, name.upper(), (x, max(y - 8, 18)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        out = String()
        out.data = json.dumps(detections)
        self.det_pub.publish(out)

        img = Image()
        img.header = msg.header
        img.height, img.width = frame.shape[:2]
        img.encoding = 'bgr8'
        img.is_bigendian = 0
        img.step = img.width * 3
        img.data = frame.tobytes()
        self.img_pub.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = CubeDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
