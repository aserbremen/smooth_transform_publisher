# !/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.timer import Timer
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from .viewpoint_manager import ViewpointManager
import os
from ament_index_python.packages import get_package_share_directory

class SmoothTransformPublisherNode(Node):
    def __init__(self):
        super().__init__('smooth_transform_publisher_node')
        
        # Declare parameters
        self.declare_parameter('viewpoints_config', 'config/viewpoints.yaml')
        self.declare_parameter('parent_frame', 'map')
        self.declare_parameter('child_frame', 'camera_viewpoint')
        self.declare_parameter('publish_rate', 100.0)  # in Hz
        
        # Get parameters
        config_file = self.get_parameter('viewpoints_config').get_parameter_value().string_value
        self.config_path = os.path.join(get_package_share_directory('smooth_transform_publisher'), config_file)
        
        # Initialize components
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.viewpoint_manager = ViewpointManager(self.config_path, self.get_parameter('publish_rate').get_parameter_value().double_value)
        self.get_logger().info(f'Viewpoints config path: {self.config_path}')
        self.viewpoint_manager.print_viewpoints()
        self.positions_spline, self.orientation_spline = self.viewpoint_manager.get_splines()
        self.start_time = None
        self.index = 0
        self.transform = TransformStamped()
        self.transform.header.frame_id = self.get_parameter('parent_frame').get_parameter_value().string_value
        self.transform.child_frame_id = self.get_parameter('child_frame').get_parameter_value().string_value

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
        if self.start_time is None:
            self.start_time = self.get_clock().now()

        elapsed_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9  # seconds

        try: 
            current_position = self.positions_spline(elapsed_time)
            current_orientation = self.orientation_spline(elapsed_time)
            
            # Create and publish transform
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = self.get_parameter('parent_frame').get_parameter_value().string_value
            transform.child_frame_id = self.get_parameter('child_frame').get_parameter_value().string_value

            transform.transform.translation.x = float(current_position[0])
            transform.transform.translation.y = float(current_position[1])
            transform.transform.translation.z = float(current_position[2])
            transform.transform.rotation.x = float(current_orientation[0])
            transform.transform.rotation.y = float(current_orientation[1])
            transform.transform.rotation.z = float(current_orientation[2])
            transform.transform.rotation.w = float(current_orientation[3])

            self.tf_broadcaster.sendTransform(transform)
        
        except ValueError:
            self.get_logger().info("Completed all viewpoints.")

        # # Create transform message
        # self.transform.header.stamp = self.get_clock().now().to_msg()

        # # Set translation
        # self.transform.transform.translation.x = pos[0]
        # self.transform.transform.translation.y = pos[1]
        # self.transform.transform.translation.z = pos[2]

        # # Set rotation (quaternion)
        # self.transform.transform.rotation.x = quat[0]
        # self.transform.transform.rotation.y = quat[1]
        # self.transform.transform.rotation.z = quat[2]
        # self.transform.transform.rotation.w = quat[3]
        
        # # Publish transform
        # self.tf_broadcaster.sendTransform(self.transform)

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