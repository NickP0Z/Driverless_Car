import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from visualization_msgs.msg import MarkerArray, Marker
from cv_bridge import CvBridge
import cv2
import numpy as np
import threading
import time

class ColorClassifier(Node):
    def __init__(self):
        super().__init__('color_classifier')
        self.bridge = CvBridge()
        
        # Load calibration
        try:
            calib_data = np.load('/home/ubuntu/ros2_ws/CONE_DETECTION_CALIBRATION.npz')
            self.camera_matrix = calib_data['mtx']
            self.dist_coeffs = calib_data['dist']
        except:
            self.camera_matrix = np.eye(3, dtype=np.float32)
            self.dist_coeffs = np.zeros((5, 1), dtype=np.float32)

        # Settings
        self.img_width = 320
        self.img_height = 240
        self.cam_height = 0.216
        self.cone_center_z = 0.10
        self.horizontal_correction_px = -30 
        self.vertical_correction_px = 10

        self.latest_frame = None
        self.frame_lock = threading.Lock()
        self.running = True

        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        lidar_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

        self.cone_sub = self.create_subscription(MarkerArray, '/cone_markers', self.cone_callback, lidar_qos)
        self.colored_cone_pub = self.create_publisher(MarkerArray, '/colored_cones', 10)
        self.debug_pub = self.create_publisher(Image, '/debug_projection', 10)

        self.camera_thread = threading.Thread(target=self.camera_loop)
        self.camera_thread.daemon = True
        self.camera_thread.start()
        self.get_logger().info('Pipeline initialized cleanly.')

    def camera_loop(self):
        cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.img_width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.img_height)
        
        while self.running:
            ret, frame = cap.read()
            if ret:
                with self.frame_lock:
                    self.latest_frame = cv2.flip(frame, -1)
            time.sleep(0.01)
        cap.release()

    def classify_color(self, frame, u, v, region_size=10):
        x1 = max(0, u - region_size); x2 = min(self.img_width, u + region_size)
        y1 = max(0, v - region_size); y2 = min(self.img_height, v + region_size)
        region = frame[y1:y2, x1:x2]
        if region.size == 0: return 'unknown'
        hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
        
        # Simple color bounds
        blue = cv2.countNonZero(cv2.inRange(hsv, np.array([100,80,50]), np.array([130,255,255])))
        yellow = cv2.countNonZero(cv2.inRange(hsv, np.array([20,80,80]), np.array([35,255,255])))
        green = cv2.countNonZero(cv2.inRange(hsv, np.array([40,50,50]), np.array([90,255,255])))
        
        res = {'blue': blue, 'yellow': yellow, 'green': green}
        best = max(res, key=res.get)
        return best if res[best] > 5 else 'unknown'

    def project_lidar_to_image(self, x, y):
        if x <= 0.1: return None
        y_drop = self.cam_height - self.cone_center_z
        img_pts, _ = cv2.projectPoints(np.array([[-y, y_drop, x]], dtype=np.float32), np.zeros((3,1)), np.zeros((3,1)), self.camera_matrix, self.dist_coeffs)
        u = int(img_pts[0][0][0] * 0.5) + self.horizontal_correction_px
        v = int(img_pts[0][0][1] * 0.5) + self.vertical_correction_px
        if 0 <= u < self.img_width and 0 <= v < self.img_height: return (u, v)
        return None

    def cone_callback(self, msg):
        with self.frame_lock:
            if self.latest_frame is None: return
            frame = self.latest_frame.copy()
            debug_frame = self.latest_frame.copy() # Create the frame for visualization
        
        colored_markers = MarkerArray()
        for marker in msg.markers:
            pixel = self.project_lidar_to_image(marker.pose.position.x, marker.pose.position.y)
            if pixel:
                u, v = pixel
                color = self.classify_color(frame, u, v)
                
                # Draw the box on the debug frame
                cv2.rectangle(debug_frame, (u-10, v-10), (u+10, v+10), (0, 255, 0), 1)
                
                cv2.putText(debug_frame, color.upper(), (u - 25, v - 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                
                m = Marker()
                m.header.frame_id = marker.header.frame_id
                m.header.stamp = self.get_clock().now().to_msg()
                m.id = marker.id
                m.type = Marker.CYLINDER
                m.action = Marker.ADD
                m.pose.position.x = marker.pose.position.x
                m.pose.position.y = marker.pose.position.y
                m.pose.position.z = 0.1
                m.scale.x, m.scale.y, m.scale.z = 0.12, 0.12, 0.25
                m.color.a = 1.0
                
                # Assign colors
                if color == 'blue': m.color.b = 1.0
                elif color == 'yellow': m.color.r = 1.0; m.color.g = 1.0
                elif color == 'green': m.color.g = 1.0
                else: m.color.r = 0.5; m.color.g = 0.5; m.color.b = 0.5
                
                m.lifetime.sec = 0
                m.lifetime.nanosec = 500000000
                colored_markers.markers.append(m)
        
        # Publish everything
        self.colored_cone_pub.publish(colored_markers)
        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug_frame, "bgr8"))
        except Exception as e:
            self.get_logger().error(f"Could not publish debug image: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = ColorClassifier()
    rclpy.spin(node)
    node.running = False
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
