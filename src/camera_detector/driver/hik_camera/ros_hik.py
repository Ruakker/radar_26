import cv2
import numpy as np
from threading import Thread, Lock
import queue
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
# from cv_bridge import CvBridge

class SimpleHikCamera(Node):
    _instance = None

    def __init__(self, topic_name="/radar_camera/image_raw"):
        """
        Initialize the ROS camera subscriber.
        
        Args:
            topic_name (str): The ROS topic to subscribe to.
        """
        if not rclpy.ok():
            rclpy.init()
        
        super().__init__('ros_hik_camera_node')
        
        # Handle case where topic_name is not a string (e.g. CfgNode passed from main.py)
        if not isinstance(topic_name, str):
            # Try to extract topic if available, otherwise default
            found = None
            if hasattr(topic_name, 'get'):
                found = topic_name.get('topic_name') or topic_name.get('topic')
            elif hasattr(topic_name, 'topic_name'):
                found = topic_name.topic_name
            
            if found and isinstance(found, str):
                self.topic_name = found
            else:
                self.topic_name = "/radar_camera/image_raw"
        else:
            self.topic_name = topic_name

        # self.bridge = CvBridge()
        
        # Queue to store images, maxsize=1 to ensure we get the latest
        self.image_queue = queue.Queue(maxsize=1)
        
        self.subscription = self.create_subscription(
            Image,
            self.topic_name,
            self.image_callback,
            10
        )
        
        self.__class__._instance = self
        
        # Start spinning in a separate thread
        self.spin_thread = Thread(target=self.spin_loop, daemon=True)
        # self.spin_thread.start() # Moved to start_streaming
        
        self.get_logger().info(f"Initialized ROS camera subscribing to: {self.topic_name}")

    def spin_loop(self):
        try:
            rclpy.spin(self)
        except Exception as e:
            print(f"ROS spin error: {e}")

    def image_callback(self, msg):
        try:
            # Manual conversion to avoid cv_bridge numpy version issues
            if msg.encoding == 'bgr8':
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                cv_image = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            elif msg.encoding == 'rgb8':
                cv_image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == 'mono8':
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
                cv_image = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)
            else:
                # Fallback: assume 3 channels if size matches
                if len(msg.data) == msg.height * msg.width * 3:
                     img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                     cv_image = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                else:
                    self.get_logger().warn(f"Unsupported encoding: {msg.encoding}")
                    return
            
            # Put into queue, dropping old if full
            if self.image_queue.full():
                try:
                    self.image_queue.get_nowait()
                except queue.Empty:
                    pass
            self.image_queue.put(cv_image)
            # print(self.image_queue.qsize())
            
        except Exception as e:
            self.get_logger().error(f"Failed to process image: {e}")

    def get_image_latest(self, group_id: str = "", timeout=1):
        try:
            # Get image from queue
            img = self.image_queue.get(timeout=timeout)
            return img, 1.0 # Return 1.0 as confidence/status like mock_hik
        except queue.Empty:
            # print("No image received from ROS topic.")
            return None, 0.0

    def register_group(self, group_id: str):
        print(f"Registered group ID: {group_id}")
    
    def start_streaming(self):
        if not self.spin_thread.is_alive():
            self.spin_thread.start()
            self.get_logger().info("Started ROS camera spinning thread.")
    
    def stop_streaming(self):
        pass

    def start_saving_threads(self):
        pass

    def stop_saving_images(self):
        pass
    
    def is_connected(self):
        return True
        
    def get_fps(self):
        return 30.0

    def close(self):
        rclpy.shutdown()
        print("ROS Camera closed.")
