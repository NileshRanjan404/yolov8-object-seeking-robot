import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np
import threading
import time
from geometry_msgs.msg import Twist  # 3
from ultralytics import YOLO


class YoloDetectorNode(Node):

    def __init__(self):
        super().__init__('yolo_detector')

        # Better model than yolov8n
        self.model = YOLO("yolov8s.pt")

        self.get_logger().info("YOLO model loaded")

        self.subscription = self.create_subscription(
            Image,
            'camera/image',
            self.image_callback,
            1
        )

        self.bridge = CvBridge()

        self.latest_frame = None
        self.frame_lock = threading.Lock()

        self.running = True

        self.spin_thread = threading.Thread(
            target=self.spin_thread_func,
            daemon=True
        )
        self.spin_thread.start()

        self.prev_time = time.time()
        # stage 2 changes 
        self.depth_frame = None
        self.depth_subscription = self.create_subscription(
            Image,
            'camera/depth_image',
            self.depth_callback,
        1
        )


        # below line 45 to line 49 i added a stuff - 1
        self.target = None 
        # Get target in separate thread
        self.input_thread = threading.Thread(target=self.get_target, daemon=True)
        self.input_thread.start()

        #3
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.target_reached = False # 6 


    def spin_thread_func(self):

        while rclpy.ok() and self.running:
            rclpy.spin_once(self, timeout_sec=0.05)
            # 57-59 added
    def get_target(self):
        self.target = input('Enter target object: ').strip().lower()
        self.get_logger().info(f'Searching for: {self.target}')


    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        with self.frame_lock:
            self.latest_frame = frame

    # 2 changes 
    def depth_callback(self, msg):
        with self.frame_lock:
            self.depth_frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
    # 3- changes also 5
    def search_behaviour(self, target_found):
        if self.target is None:
            return
        if target_found:  # let hunt_target handle it
            return
        if self.target_reached:
            return
        twist = Twist()
        self.get_logger().info('Searching...')
        twist.angular.z = 0.3
        self.cmd_vel_pub.publish(twist)
    # 5- changes 
    def hunt_target(self, cx, frame_width, distance):
        if self.target_reached:
            return
        twist = Twist()
    
        frame_center = frame_width // 2
        error = cx - frame_center
    
        if distance > 0.8:
            twist.linear.x = 0.3   # always move forward
            twist.angular.z = -0.5 * (error / frame_width)  # steer while moving
            self.get_logger().info(f'Distance: {distance:.1f} m')
    
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.cmd_vel_pub.publish(twist)
            self.get_logger().info('Mission Completed')
            self.get_logger().info('Target Reached Successfully')
            self.target_reached = True
    
        self.cmd_vel_pub.publish(twist)
    
    def stop_robot(self):
        self.cmd_vel_pub.publish(Twist())  # all velocities are zero

    def get_distance(self, cx, cy):
        # Median of a 5x5 patch, ignoring nan, inf and zero readings
        with self.frame_lock:
            if self.depth_frame is None:
                return None
            patch = self.depth_frame[max(cy - 2, 0):cy + 3, max(cx - 2, 0):cx + 3]
            valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size == 0:
            return None
        return float(np.median(valid))

    def stop(self):

        self.running = False

        # Do not leave the robot driving when the window is closed
        if rclpy.ok():
            self.stop_robot()

        if self.spin_thread.is_alive():
            self.spin_thread.join(timeout=1)

    def display_image(self):

        cv2.namedWindow(
            "YOLO Detection",
            cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO
        )

        cv2.resizeWindow("YOLO Detection", 1600, 900)

        while rclpy.ok() and self.running:

            with self.frame_lock:
                frame = None if self.latest_frame is None else self.latest_frame.copy()

            if frame is not None:

                result = self.run_yolo(frame)

                cv2.imshow("YOLO Detection", result)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('q') or key == 27:
                self.running = False
                break

        cv2.destroyAllWindows()

    def run_yolo(self, frame):

        CONF_THRESHOLD = 0.35
        results = self.model(
            frame,
            conf=CONF_THRESHOLD,
            imgsz=640,
            verbose=False
        )

        detections = []
        nearest = None  # (distance, cx) of the closest matching object
        for result in results:
            for box in result.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                class_id = int(box.cls[0])
                confidence = float(box.conf[0])
                class_name = self.model.names[class_id]
                # Only process target object ( added 122-123)-1
                if self.target is None or class_name.lower() != self.target:
                    continue

                detections.append(
                    f"{class_name} ({confidence:.2f})"
                )
                color = self.class_color(class_id)
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2
                )
                label = f"{class_name} {confidence:.2f}"

                (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
                )
                text_y = max(y1 - 10, th + 10)

                cv2.rectangle(frame, (x1, text_y - th - baseline), (x1 + tw + 10, text_y + baseline), color, -1
                )
                cv2.putText(frame, label, (x1 + 5, text_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2
                )
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                cv2.circle(frame, (cx, cy), 5, color, -1
                )
                # Get distance - 2
                distance = self.get_distance(cx, cy)

                if distance is not None:
                    self.get_logger().info(
                        f'Target Found\nDistance to {class_name}: {distance:.2f} m')
                    cv2.putText(frame, f'Dist: {distance:.2f}m',
                        (cx, cy - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                    if nearest is None or distance < nearest[0]:
                        nearest = (distance, cx)
        # line 189-190 added change 3
        target_found = len(detections) > 0
        if nearest is not None:
            self.hunt_target(nearest[1], frame.shape[1], nearest[0])  # 5 changes
        elif target_found and not self.target_reached:
            # Target is visible but its distance is unknown, so wait
            self.stop_robot()
            self.get_logger().info('No valid depth, waiting')
        self.search_behaviour(target_found)
        current_time = time.time()
        fps = 1.0 / max(current_time - self.prev_time, 1e-6)
        self.prev_time = current_time
        dashboard_width = 350
        dashboard = np.zeros(
            (frame.shape[0], dashboard_width, 3),
            dtype=np.uint8
        )

        cv2.putText(
            dashboard, "Detections", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2
        )

        cv2.putText(dashboard,f"FPS : {fps:.1f}", (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
        )

        cv2.putText(dashboard, f"Objects : {len(detections)}", (20, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
        )
        
        cv2.putText(dashboard, f"Target: {self.target or 'waiting...'}",(20, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2 #1
        )


        y = 200

        for det in detections[:25]:

            cv2.putText(dashboard, det, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1
            )

            y += 30

        combined = np.hstack((frame, dashboard))

        return combined
    # 3 changes 
    

    def class_color(self, class_id):

        np.random.seed(class_id)

        return tuple(
            int(c)
            for c in np.random.randint(100, 255, 3)
        )


def main(args=None):

    print("OpenCV Version:", cv2.__version__)

    rclpy.init(args=args)

    node = YoloDetectorNode()

    try:
        node.display_image()

    except KeyboardInterrupt:
        pass

    finally:

        node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()