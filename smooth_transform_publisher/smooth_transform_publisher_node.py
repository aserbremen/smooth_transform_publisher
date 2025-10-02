# !/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.timer import Timer
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from .viewpoint_manager import ViewpointManager
from .spline_interpolator import SplineInterpolator
import os
from ament_index_python.packages import get_package_share_directory

class SmoothTransformPublisherNode(Node):
    def __init__(self):
        super().__init__('smooth_transform_publisher_node')
        
        # Declare parameters
        self.declare_parameter('viewpoints_config', 'config/viewpoints_config.yaml')
        self.declare_parameter('parent_frame', 'map')
        self.declare_parameter('child_frame', 'camera_viewpoint')
        
        # Get parameters
        config_file = self.get_parameter('viewpoints_config').get_parameter_value().string_value
        package_share_directory = get_package_share_directory('smooth_transform_publisher')
        self.config_path = os.path.join(package_share_directory, config_file)
        
        # Initialize components
        self.tf_broadcaster = TransformBroadcaster(self)
        # self.viewpoint_manager = ViewpointManager(self.config_path)
        # self.spline_interpolator = SplineInterpolator()  # No arguments needed now
        
        # Load viewpoints and start
        # self.load_viewpoints()
        self.x = 0.0  # Placeholder for x position
        
        # Create timer for publishing transforms at 100 Hz
        self.timer = self.create_timer(0.01, self.publish_transform)
        
        self.get_logger().info(f'Camera viewpoint node started with config: {self.config_path}')
        
    def load_viewpoints(self):
        """Load viewpoints from configuration file"""
        if self.viewpoint_manager.load_viewpoints():
            self.get_logger().info(f'Loaded {len(self.viewpoint_manager.viewpoints)} viewpoints')
            self.viewpoint_manager.start_transition()
        else:
            self.get_logger().error('Failed to load viewpoints')
        
    def publish_transform(self):
        """Publish the current camera transform"""
        # if not self.viewpoint_manager.is_transitioning():
        #     return
            
        # current_pose = self.viewpoint_manager.get_current_pose()
        # if current_pose is None:
        #     return
        
        # Create transform message
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.get_parameter('parent_frame').get_parameter_value().string_value
        transform.child_frame_id = self.get_parameter('child_frame').get_parameter_value().string_value

        # Set translation
        # transform.transform.translation.x = float(current_pose['position'][0])
        # transform.transform.translation.y = float(current_pose['position'][1])
        # transform.transform.translation.z = float(current_pose['position'][2])
        transform.transform.translation.x = self.x
        self.x += 0.01
        transform.transform.translation.y = 0.0  # Placeholder
        transform.transform.translation.z = 0.0  # Placeholder

        # Set rotation (quaternion)
        # transform.transform.rotation.x = float(current_pose['orientation'][0])
        # transform.transform.rotation.y = float(current_pose['orientation'][1])
        # transform.transform.rotation.z = float(current_pose['orientation'][2])
        # transform.transform.rotation.w = float(current_pose['orientation'][3])
        transform.transform.rotation.x = 0.0  # Placeholder
        transform.transform.rotation.y = 0.0  # Placeholder
        transform.transform.rotation.z = 0.0  # Placeholder
        transform.transform.rotation.w = 1.0  # Placeholder
        
        # Publish transform
        self.tf_broadcaster.sendTransform(transform)

def main(args=None):
    rclpy.init(args=args)
    smooth_transform_publisher_node = SmoothTransformPublisherNode()
    
    try:
        rclpy.spin(smooth_transform_publisher_node)
    except KeyboardInterrupt:
        pass
    finally:
        smooth_transform_publisher_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()