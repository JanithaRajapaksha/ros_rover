#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
import serial
import math

def trilaterate(d1, d2, anchor1, anchor2):
    x1, y1 = anchor1
    x2, y2 = anchor2

    dx = x2 - x1
    dy = y2 - y1
    dist = math.hypot(dx, dy)

    # Check for intersection possibility
    if dist > (d1 + d2) or dist < abs(d1 - d2):
        return None  # No intersection

    a = (d1**2 - d2**2 + dist**2) / (2 * dist)
    h = math.sqrt(max(d1**2 - a**2, 0))

    x0 = x1 + a * dx / dist
    y0 = y1 + a * dy / dist

    inter1 = (x0 + h * dy / dist, y0 - h * dx / dist)
    inter2 = (x0 - h * dy / dist, y0 + h * dx / dist)

    return inter1, inter2

class UWBCirclePublisher(Node):
    def __init__(self):
        super().__init__('uwb_circle_publisher')
        self.pub = self.create_publisher(Marker, '/uwb_circles', 10)

        # Serial ports
        self.ser1 = serial.Serial('/dev/ttyUSB1', 115200, timeout=0)
        self.ser2 = serial.Serial('/dev/ttyUSB0', 115200, timeout=0)

        # Anchor positions
        self.anchor1 = (0.0, 0.0)
        self.anchor2 = (0.3, 0.0)

        self.timer = self.create_timer(0.1, self.publish_markers)

    def read_distance(self, ser):
        try:
            if ser.in_waiting:
                line = ser.readline().decode().strip()
                return float(line)
        except (ValueError, OSError):
            return None
        return None

    def publish_markers(self):
        d1 = self.read_distance(self.ser1)
        d2 = self.read_distance(self.ser2)

        if d1 is None or d2 is None:
            return

        self.get_logger().info(f"Anchor1 distance: {d1:.3f} m, Anchor2 distance: {d2:.3f} m")

        markers = []

        # --- Circles for anchors ---
        for i, (anchor, radius) in enumerate([(self.anchor1, d1), (self.anchor2, d2)]):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'uwb_circles'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = anchor[0]
            m.pose.position.y = anchor[1]
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0
            m.scale.x = radius * 2
            m.scale.y = radius * 2
            m.scale.z = 0.01
            m.color.r = 0.0 if i == 0 else 1.0
            m.color.g = 1.0 if i == 0 else 0.0
            m.color.b = 0.0
            m.color.a = 0.5
            markers.append(m)

        # --- Intersection points ---
        inters = trilaterate(d1, d2, self.anchor1, self.anchor2)
        if inters:
            for idx, (x, y) in enumerate(inters):
                m = Marker()
                m.header.frame_id = 'map'
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns = 'uwb_points'
                m.id = 10 + idx  # unique IDs
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = x
                m.pose.position.y = y
                m.pose.position.z = 0.05  # slightly above the circles
                m.pose.orientation.w = 1.0
                m.scale.x = 0.02
                m.scale.y = 0.02
                m.scale.z = 0.02
                m.color.r = 1.0
                m.color.g = 0.0
                m.color.b = 1.0
                m.color.a = 1.0
                markers.append(m)

        # Publish all markers
        for m in markers:
            self.pub.publish(m)

def main(args=None):
    rclpy.init(args=args)
    node = UWBCirclePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


# import rclpy
# from rclpy.node import Node
# from visualization_msgs.msg import Marker
# import serial

# class UWBCirclePublisher(Node):
#     def __init__(self):
#         super().__init__('uwb_circle_publisher')
#         self.pub = self.create_publisher(Marker, '/uwb_circles', 10)

#         # -------------------- Serial Ports --------------------
#         self.ser1 = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)
#         self.ser2 = serial.Serial('/dev/ttyUSB2', 115200, timeout=0.1)

#         # -------------------- Anchor positions (meters) --------------------
#         self.anchor1 = (0.0, 0.0)
#         self.anchor2 = (0.3, 0.0)  # 30 cm apart

#         # -------------------- Timer to publish at 10 Hz --------------------
#         self.timer = self.create_timer(0.1, self.publish_circles)

#     def read_distance(self, ser):
#         try:
#             if ser.in_waiting:
#                 line = ser.readline().decode().strip()
#                 return float(line)
#         except (ValueError, OSError):
#             return None
#         return None

#     def publish_circles(self):
#         d1 = self.read_distance(self.ser1)
#         d2 = self.read_distance(self.ser2)

#         if d1 is None or d2 is None:
#             return

#         # Print distances to console
#         self.get_logger().info(f"Anchor1 distance: {d1:.3f} m, Anchor2 distance: {d2:.3f} m")

#         # Publish markers for each anchor
#         for i, (anchor, radius) in enumerate([(self.anchor1, d1), (self.anchor2, d2)]):
#             marker = Marker()
#             marker.header.frame_id = 'map'
#             marker.header.stamp = self.get_clock().now().to_msg()
#             marker.ns = 'uwb'
#             marker.id = i
#             marker.type = Marker.SPHERE
#             marker.action = Marker.ADD
#             marker.pose.position.x = anchor[0]
#             marker.pose.position.y = anchor[1]
#             marker.pose.position.z = 0.0
#             marker.pose.orientation.w = 1.0
#             marker.scale.x = radius * 2  # diameter
#             marker.scale.y = radius * 2
#             marker.scale.z = 0.01  # flat circle
#             marker.color.r = 0.0 if i == 0 else 1.0
#             marker.color.g = 1.0 if i == 0 else 0.0
#             marker.color.b = 0.0
#             marker.color.a = 0.5
#             self.pub.publish(marker)

# def main(args=None):
#     rclpy.init(args=args)
#     node = UWBCirclePublisher()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()



# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import PointStamped
# import serial
# import math

# # -------------------- Trilateration function --------------------
# def trilaterate(d1, d2, anchor1, anchor2, prev_pos=None):
#     x1, y1 = anchor1
#     x2, y2 = anchor2

#     dx = x2 - x1
#     dy = y2 - y1
#     dist = math.hypot(dx, dy)

#     # Check for valid intersection
#     if dist > (d1 + d2) or dist < abs(d1 - d2):
#         # No intersection, return previous position or center
#         if prev_pos is not None:
#             return prev_pos
#         else:
#             return ( (x1+x2)/2, (y1+y2)/2 )

#     # Distance along the line between anchors
#     a = (d1**2 - d2**2 + dist**2) / (2 * dist)
#     h = math.sqrt(max(d1**2 - a**2, 0))

#     # Base point along the line
#     x0 = x1 + a * dx / dist
#     y0 = y1 + a * dy / dist

#     # Intersection points
#     inter1 = (x0 + h * dy / dist, y0 - h * dx / dist)
#     inter2 = (x0 - h * dy / dist, y0 + h * dx / dist)

#     # Choose closest to previous position
#     if prev_pos is not None:
#         d1_prev = math.hypot(inter1[0]-prev_pos[0], inter1[1]-prev_pos[1])
#         d2_prev = math.hypot(inter2[0]-prev_pos[0], inter2[1]-prev_pos[1])
#         if d1_prev < d2_prev:
#             return inter1
#         else:
#             return inter2
#     else:
#         return inter1  # default
# # ----------------------------------------------------------------

# class UserPositionPublisher(Node):
#     def __init__(self):
#         super().__init__('user_position_publisher')
#         self.pub = self.create_publisher(PointStamped, '/user_position', 10)

#         # -------------------- Serial Ports --------------------
#         self.ser1 = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)  # Anchor 1
#         self.ser2 = serial.Serial('/dev/ttyUSB1', 115200, timeout=0.1)  # Anchor 2

#         # Anchor positions in meters (rover frame)
#         self.anchor1 = (0.0, 0.0)
#         self.anchor2 = (0.3, 0.0)  # 30 cm apart

#         # Previous position for intersection disambiguation
#         self.prev_pos = None

#         # Timer to update at 10 Hz
#         self.timer = self.create_timer(0.1, self.publish_position)

#     def read_distance(self, ser):
#         try:
#             if ser.in_waiting:
#                 line = ser.readline().decode().strip()  # read one line
#                 return float(line)  # directly convert to float
#         except ValueError:
#             # If the line is not a valid float
#             return None
#         return None


#     def publish_position(self):
#         d1 = self.read_distance(self.ser1)
#         d2 = self.read_distance(self.ser2)

#         if d1 is None or d2 is None:
#             return  # wait for valid readings

#         # Compute 2D position
#         x, y = trilaterate(d1, d2, self.anchor1, self.anchor2, self.prev_pos)
#         self.prev_pos = (x, y)

#         # Publish ROS2 message
#         msg = PointStamped()
#         msg.header.stamp = self.get_clock().now().to_msg()
#         msg.header.frame_id = 'map'  # RViz fixed frame
#         msg.point.x = x
#         msg.point.y = y
#         msg.point.z = 0.0

#         self.pub.publish(msg)
#         self.get_logger().info(f"User position: x={x:.2f}, y={y:.2f}")

# # -------------------- Main --------------------
# def main(args=None):
#     rclpy.init(args=args)
#     node = UserPositionPublisher()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()
