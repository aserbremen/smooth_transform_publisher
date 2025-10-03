import rclpy
from rclpy.node import Node
from rclpy.time import Time
import yaml
import numpy as np
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class ViewpointManager:
    def __init__(self, config_file_path, publish_rate):
        self.config_file_path = config_file_path
        self.publish_rate = publish_rate
        self.viewpoints = []
        self.current_index = 0
        self.transition_start_time = None
        self.stay_start_time = None
        self.transitioning = False
        self.staying = False

        self.load_viewpoints()

        self.interpolate_viewpoints()
        
    def load_viewpoints(self):
        """Load viewpoints from YAML configuration file"""
        try:
            with open(self.config_file_path, 'r') as file:
                config = yaml.safe_load(file)
                rclpy.logging.get_logger('ViewpointManager').info(f"Loading viewpoints from {self.config_file_path}")
                self.ros_params = config.get('/**', {}).get('ros__parameters', {})
                self.viewpoints = self.ros_params.get('viewpoints', [])
                rclpy.logging.get_logger('ViewpointManager').info(f"Loaded {len(self.viewpoints)} viewpoints")
                return True
        except Exception as e:
            rclpy.logging.get_logger('ViewpointManager').error(f"Error loading viewpoints: {e}")
            return False
    
    def print_viewpoints(self):
        for i, vp in enumerate(self.viewpoints):
            rclpy.logging.get_logger('ViewpointManager').info(f"Viewpoint {i}: Position {vp['position']}, Orientation {vp['orientation']}, Transition Time {vp.get('transition_time', 1.0)}, Stay Time {vp.get('stay_time', 2.0)}")

    def interpolate_viewpoints(self):
        """ Interpolate viewpoints using cubic splines taking into account transition time and publish rate """
        if len(self.viewpoints) < 2:
            rclpy.logging.get_logger('ViewpointManager').warn("Not enough viewpoints to interpolate.")
            return
        
        # Prepare data for interpolation
        positions = np.array([vp['position'] for vp in self.viewpoints])
        orientations = np.array([vp['orientation'] for vp in self.viewpoints])
        transition_times = np.array([vp.get('transition_time', 1.0) for vp in self.viewpoints])
        # stay_times = np.array([vp.get('stay_time', 2.0) for vp in self.viewpoints])
        
        total_times = transition_times 
        cumulative_times = np.cumsum(total_times)
        
        # Create time vector based on publish rate
        total_duration = cumulative_times[-1]
        num_samples = int(total_duration * self.publish_rate)
        time_vector = np.linspace(0, total_duration, num_samples)
        
        # Interpolate positions and orientations
        from scipy.interpolate import CubicSpline
        
        self.position_spline = CubicSpline(cumulative_times, positions, axis=0)
        self.orientation_spline = CubicSpline(cumulative_times, orientations, axis=0)
        rclpy.logging.get_logger('ViewpointManager').info(f"Created splines for {len(self.viewpoints)} viewpoints over {total_duration:.2f} seconds with {num_samples} samples.")
        rclpy.logging.get_logger('ViewpointManager').info(f"position spline: {self.position_spline}")
        
        rclpy.logging.get_logger('ViewpointManager').info("Interpolation of viewpoints completed.")

    def get_splines(self):
        return self.position_spline, self.orientation_spline


    def start_transition(self):
        """Start the transition sequence"""
        if len(self.viewpoints) > 0:
            self.current_index = 0
            self.transition_start_time = rclpy.clock.Clock().now()
            self.transitioning = True
            self.staying = False
            
    def is_transitioning(self):
        """Check if currently transitioning between viewpoints"""
        return self.transitioning or self.staying
    
    def get_current_pose(self):
        """Get the current interpolated pose"""
        if not self.viewpoints or self.current_index >= len(self.viewpoints):
            return None
            
        current_viewpoint = self.viewpoints[self.current_index]
        current_time = rclpy.clock.Clock().now()
        
        if self.transitioning and self.transition_start_time:
            # Calculate transition progress
            elapsed_time = (current_time - self.transition_start_time).nanoseconds / 1e9
            transition_duration = current_viewpoint.get('transition_time', 1.0)
            
            if elapsed_time < transition_duration:
                # Still transitioning - interpolate between previous and current viewpoint
                t = elapsed_time / transition_duration
                return self._interpolate_pose(t)
            else:
                # Transition complete - start staying at current viewpoint
                self.transitioning = False
                self.staying = True
                self.stay_start_time = current_time
                return {
                    'position': current_viewpoint['position'],
                    'orientation': current_viewpoint['orientation']
                }
        
        elif self.staying and self.stay_start_time:
            # Staying at current viewpoint
            stay_duration = current_viewpoint.get('stay_time', 2.0)
            elapsed_stay_time = (current_time - self.stay_start_time).nanoseconds / 1e9
            
            if elapsed_stay_time >= stay_duration:
                # Stay time complete - move to next viewpoint
                self.next_viewpoint()
                
            return {
                'position': current_viewpoint['position'],
                'orientation': current_viewpoint['orientation']
            }
        
        return None
    
    def _interpolate_pose(self, t):
        """Interpolate between previous and current viewpoint"""
        current_viewpoint = self.viewpoints[self.current_index]
        
        if self.current_index == 0:
            # First viewpoint - no interpolation needed
            return {
                'position': current_viewpoint['position'],
                'orientation': current_viewpoint['orientation']
            }
        
        previous_viewpoint = self.viewpoints[self.current_index - 1]
        
        # Linear interpolation for position
        prev_pos = np.array(previous_viewpoint['position'])
        curr_pos = np.array(current_viewpoint['position'])
        interpolated_position = prev_pos + t * (curr_pos - prev_pos)
        
        # SLERP interpolation for quaternions would be better, but using linear for now
        prev_quat = np.array(previous_viewpoint['orientation'])
        curr_quat = np.array(current_viewpoint['orientation'])
        interpolated_orientation = prev_quat + t * (curr_quat - prev_quat)
        
        # Normalize quaternion
        interpolated_orientation = interpolated_orientation / np.linalg.norm(interpolated_orientation)
        
        return {
            'position': interpolated_position.tolist(),
            'orientation': interpolated_orientation.tolist()
        }
    
    def next_viewpoint(self):
        """Move to the next viewpoint"""
        self.current_index += 1
        
        if self.current_index < len(self.viewpoints):
            # Start transition to next viewpoint
            self.transition_start_time = rclpy.clock.Clock().now()
            self.transitioning = True
            self.staying = False
        else:
            # Reached end of viewpoints - stop or loop
            self.transitioning = False
            self.staying = False
            # Optionally reset to beginning for looping:
            # self.current_index = 0
            # self.start_transition()
    
    def is_time_to_switch(self):
        """Check if it's time to switch to the next viewpoint"""
        # This method might be redundant since we handle timing in get_current_pose
        return not (self.transitioning or self.staying)