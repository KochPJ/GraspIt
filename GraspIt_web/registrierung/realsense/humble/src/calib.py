import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CompressedImage
from std_srvs.srv import Trigger
from cv_bridge import CvBridge
import cv2 
from rclpy.executors import MultiThreadedExecutor
import os
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from message_filters import Subscriber, ApproximateTimeSynchronizer
import numpy as np
import threading

class DualCameraSaver(Node):
    def __init__(self):
        super().__init__("dual_camera_server")

        self.bridge = CvBridge()

        self.output_dir = "saved_images"
        os.makedirs(self.output_dir, exist_ok=True)

        self.image_count = 0

        self.cam1_topic = "/robi1/cam_260322271196/color/image_raw"
        self.cam2_topic = "/robi1/cam_419122270994/color/image_raw"
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.latest_cam1 = None
        self.latest_cam2 = None
        self.latest_stamp_cam1 = None
        self.latest_stamp_cam1 = None

        self.save_count = 0

        self.lock = threading.Lock()

        self.cam1_sub = Subscriber(
                                self,
                                CompressedImage,
                                self.cam1_topic,
                                qos_profile=qos)
        self.cam2_sub = Subscriber(
                                self,
                                CompressedImage,
                                self.cam2_topic,
                                qos_profile=qos)
    
        self.sync = ApproximateTimeSynchronizer(
            [self.cam1_sub, self.cam2_sub],
            queue_size=10,
            slop=0.2
        )
        self.sync.registerCallback(self.synced_image_callback)
        self.save_service = self.create_service(
            Trigger, 
            "save_latest_synced_images",
            self.handle_save_request
        )

        self.get_logger().info("Dual Camera Saver started, waiting for synchronous image pair")
    
    def synced_image_callback(self, cam1_msg, cam2_msg):
        with self.lock:
            self.latest_cam1 = cam1_msg
            self.latest_cam2 = cam2_msg
            self.latest_stamp_cam1 = cam1_msg.header.stamp
            self.latest_stamt_cam2 = cam2_msg.header.stamp
        
        self.get_logger().debug("Updated latest synchroniced image pair")
    
    def handle_save_request(self, request, response):
        with self.lock:
            cam1_msg = self.latest_cam1
            cam2_msg = self.latest_cam2
            save_index = self.save_count 
            self.save_count += 1
        
        if cam1_msg is None or cam2_msg is None:
            response.success = False
            response.message = "No synchronized image pair available yet"
            return response
        try:
            cam1_img = self.decode_compressed_image(cam1_msg)
            cam2_img = self.decode_compressed_image(cam2_msg)
            if cam1_msg is None or cam2_img is None:
                response.success = False
                response.message = "Failed to decode either image"
                return response

            cam1_filename = os.path.join(
                self.output_dir,
                f"cam_1_{save_index:04d}.png"
            )

            cam2_filename = os.path.join(
                self.output_dir,
                f"cam_2_{save_index:04d}.png"
            )
            ok1 = cv2.imwrite(cam1_filename, cam1_img)
            ok2 = cv2.imwrite(cam2_filename, cam2_img)

            if not ok1 or not ok2:
                response.success = False
                response.message = "Failed to save either image"
                return response
            
            response.success = True
            response.message = f"Saved: {cam1_filename}, {cam2_filename}"
        except Exception as e:
            response.success = False
            response.message = f"Failed to save images: {e}"

        return response

    def decode_compressed_image(self, msg):
        np_arr = np.frombuffer(msg.data, np.uint8)
        image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        return image

def main():
    rclpy.init()
    node = DualCameraSaver()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass

    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()