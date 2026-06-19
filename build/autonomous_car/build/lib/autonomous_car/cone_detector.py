import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray, Marker
from geometry_msgs.msg import Point
import math
import numpy as np

class ConeDetector(Node):
    def __init__(self):
        super().__init__('cone_detector')

        # Tuning parameters
        self.MIN_CLUSTER_POINTS = 4
        self.MAX_CLUSTER_POINTS = 15
        self.MAX_CLUSTER_RADIUS = 0.10   # meters, solo cup is ~7.5cm radius
        self.CLUSTER_GAP = 0.08        # meters, max gap between points in a cluster
        self.MAX_RANGE = 4.0             # meters, max detection range

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/cone_markers', 10)

        self.get_logger().info('Cone detector started')

    def scan_callback(self, msg):
        # Convert scan to cartesian points, filtering out nans and out of range
        points = []
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < 0.1 or r > self.MAX_RANGE:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            points.append((x, y))

        if not points:
            return

        # Cluster points
        clusters = self.cluster_points(points)

        # Filter clusters by size to find cones
        cone_positions = []
        for cluster in clusters:
            if self.MIN_CLUSTER_POINTS <= len(cluster) <= self.MAX_CLUSTER_POINTS:
                cx = sum(p[0] for p in cluster) / len(cluster)
                cy = sum(p[1] for p in cluster) / len(cluster)
                # Check cluster radius
                radius = max(math.sqrt((p[0]-cx)**2 + (p[1]-cy)**2) for p in cluster)
                if radius <= self.MAX_CLUSTER_RADIUS:
                    cone_positions.append((cx, cy))

        self.publish_markers(cone_positions)
        self.get_logger().info(f'Detected {len(cone_positions)} cones')

    def cluster_points(self, points):
        clusters = []
        used = [False] * len(points)

        for i in range(len(points)):
            if used[i]:
                continue
            cluster = [points[i]]
            used[i] = True
            
            # Keep expanding cluster until no new points are added
            changed = True
            while changed:
                changed = False
                for j in range(len(points)):
                    if used[j]:
                        continue
                    # Check distance to every point already in cluster
                    for cp in cluster:
                        dist = math.sqrt((cp[0]-points[j][0])**2 + (cp[1]-points[j][1])**2)
                        if dist < self.CLUSTER_GAP:
                            cluster.append(points[j])
                            used[j] = True
                            changed = True
                            break

            clusters.append(cluster)

        return clusters

    def publish_markers(self, cone_positions):
        marker_array = MarkerArray()
        for i, (cx, cy) in enumerate(cone_positions):
            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = cx
            marker.pose.position.y = cy
            marker.pose.position.z = 0.1
            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.2
            marker.color.r = 1.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            marker_array.markers.append(marker)
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = ConeDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
