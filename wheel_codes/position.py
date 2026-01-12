#!/usr/bin/env python3
"""
Inverse Kinematics Position Control
Move robot to X,Y coordinates using differential drive kinematics
"""

import time
import math
from l2db_motor_driver import L2DBMotorDriver


class InverseKinematicsController:
    """Differential drive robot with inverse kinematics"""
    
    def __init__(self):
        # Robot parameters
        self.wheel_diameter = 0.243  
        self.wheel_base = 0.5975     
        self.encoder_resolution = 4096
        
        # Calculate counts per meter
        wheel_circumference = math.pi * self.wheel_diameter
        self.counts_per_meter = self.encoder_resolution / wheel_circumference
        
        # Create motor drivers
        self.motor1 = L2DBMotorDriver('socketcan', 'can0', 1)  # Left
        self.motor2 = L2DBMotorDriver('socketcan', 'can0', 2)  # Right
        
        # Robot pose (x, y, theta in radians)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0  # Heading angle
        
        print(f"Robot: {self.wheel_diameter*100:.1f}cm wheels, {self.wheel_base*100:.0f}cm base")
        print(f"Counts per meter: {self.counts_per_meter:.0f}")
    
    def setup(self):
        """Setup motors for position control"""
        print("Setting up inverse kinematics control...")
        
        # Initialize and set position mode
        if not (self.motor1.initialize() and self.motor2.initialize()):
            return False
        
        if not (self.motor1.set_operation_mode(1) and self.motor2.set_operation_mode(1)):
            return False
        
        # Set motion parameters
        self.motor1.set_acceleration(1.9)
        self.motor2.set_acceleration(1.9)
        self.motor1.set_deceleration(1.9)
        self.motor2.set_deceleration(1.9)

        self.s_curve(30, 65536000)

        profile_vel = int(50 * 512 * self.encoder_resolution / 1875)
        self.motor1.send_sdo_write(0x6081, 0x00, profile_vel, 4)
        self.motor2.send_sdo_write(0x6081, 0x00, profile_vel, 4)
        time.sleep(0.2)
        
        # Enable motors
        if not (self.motor1.enable() and self.motor2.enable()):
            return False
        
        time.sleep(0.5)
        
        if self.motor1.has_error() or self.motor2.has_error():
            print("Motors have errors!")
            return False
        
        print("✓ Inverse kinematics ready")
        return True
    
    def s_curve(self, min_rpm, time):
        self.motor1.send_sdo_write(0x5000, 0x02, min_rpm, 4)
        self.motor2.send_sdo_write(0x5000, 0x02, min_rpm, 4)   
        self.motor1.send_sdo_write(0x5000, 0x04, time, 4)
        self.motor2.send_sdo_write(0x5000, 0x04, time, 4)


    def update_pose(self, left_distance, right_distance):
        """
        Update robot pose based on wheel movements
        
        Args:
            left_distance: Left wheel distance traveled (meters)
            right_distance: Right wheel distance traveled (meters)
        """
        # Calculate robot movement
        distance = (left_distance + right_distance) / 2.0
        delta_theta = (right_distance - left_distance) / self.wheel_base
        
        # Update pose
        self.x += distance * math.cos(self.theta + delta_theta / 2.0)
        self.y += distance * math.sin(self.theta + delta_theta / 2.0)
        self.theta += delta_theta
        
        # Normalize angle to [-pi, pi]
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))
    
    def move_to_point(self, target_x, target_y, timeout=60):
        """
        Move robot to target X,Y coordinate
        
        Args:
            target_x: Target X coordinate (meters)
            target_y: Target Y coordinate (meters)
            timeout: Maximum time for movement
            
        Returns:
            bool: True if successful
        """
        print(f"\nMoving to point ({target_x:.2f}, {target_y:.2f})")
        print(f"Current pose: ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)")
        
        # Calculate required movement
        dx = target_x - self.x
        dy = target_y - self.y
        distance = math.sqrt(dx*dx + dy*dy)
        target_angle = math.atan2(dy, dx)
        
        print(f"Required: distance={distance:.2f}m, angle={math.degrees(target_angle):.1f}°")
        
        if distance < 0.01:  # Already at target
            print("✓ Already at target")
            return True
        
        # Step 1: Turn to face target
        angle_diff = target_angle - self.theta
        # Normalize to [-pi, pi]
        angle_diff = math.atan2(math.sin(angle_diff), math.cos(angle_diff))

        if abs(angle_diff) > 0.0574533:  # 3.3 degree tolerance
            print(f"Step 1: Turning {math.degrees(angle_diff):.1f}°")
            if not self.turn_angle(angle_diff):
                return False
            time.sleep(1)
        
        # Step 2: Move forward to target
        print(f"Step 2: Moving forward {distance:.2f}m")
        if not self.move_distance(distance):
            return False
        
        # Check final position
        final_distance = math.sqrt((target_x - self.x)**2 + (target_y - self.y)**2)
        print(f"✓ Reached ({self.x:.2f}, {self.y:.2f}), error: {final_distance:.3f}m")

        return final_distance < 0.05  # 5cm tolerance

    def turn_angle(self, angle_rad, timeout=30):
        """
        Turn robot by specified angle
        
        Args:
            angle_rad: Angle to turn in radians (positive = left)
            timeout: Maximum time
            
        Returns:
            bool: True if successful
        """
        # Calculate wheel distances for pure rotation
        # For turning: left_distance = -right_distance
        arc_distance = abs(angle_rad) * self.wheel_base / 2.0
        
        if angle_rad > 0:  # Turn left
            left_distance = -arc_distance
            right_distance = arc_distance
        else:  # Turn right
            left_distance = arc_distance
            right_distance = -arc_distance
        
        return self.execute_wheel_movement(left_distance, right_distance, timeout)
    
    def move_distance(self, distance, timeout=30):
        """
        Move robot forward/backward
        
        Args:
            distance: Distance to move (positive = forward)
            timeout: Maximum time
            
        Returns:
            bool: True if successful
        """
        return self.execute_wheel_movement(distance, distance, timeout)
    
    def execute_wheel_movement(self, left_distance, right_distance, timeout=30):
        """
        Execute wheel movement and update pose
        
        Args:
            left_distance: Left wheel distance (meters)
            right_distance: Right wheel distance (meters)
            timeout: Maximum time
            
        Returns:
            bool: True if successful
        """
        # Convert to encoder counts
        left_counts = int(left_distance * self.counts_per_meter)
        right_counts = int(right_distance * self.counts_per_meter)
        
        # For differential drive: left motor negative, right motor positive
        motor1_counts = -left_counts   # Left wheel (motor1)
        motor2_counts = right_counts   # Right wheel (motor2)
        
        print(f"  Wheel distances: L={left_distance:.3f}m, R={right_distance:.3f}m")
        print(f"  Motor counts: M1={motor1_counts}, M2={motor2_counts}")
        
        # Get starting positions
        start_pos1 = self.motor1.get_actual_position()
        start_pos2 = self.motor2.get_actual_position()
        
        if start_pos1 is None or start_pos2 is None:
            print("✗ Failed to read start positions")
            return False
        
        # Send relative position commands
        self.motor1.send_sdo_write(0x607B, 0x00, motor1_counts & 0xFFFFFFFF, 4)
        self.motor2.send_sdo_write(0x607B, 0x00, motor2_counts & 0xFFFFFFFF, 4)
        
        # Monitor movement
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            pos1 = self.motor1.get_actual_position()
            pos2 = self.motor2.get_actual_position()
            
            if pos1 is None or pos2 is None:
                continue
            
            # Calculate actual movement
            actual_counts1 = pos1 - start_pos1
            actual_counts2 = pos2 - start_pos2
            
            # Check completion
            error1 = abs(actual_counts1 - motor1_counts)
            error2 = abs(actual_counts2 - motor2_counts)
            
            if error1 < 50 and error2 < 50:  # Within tolerance
                # Update robot pose
                actual_left = -actual_counts1 / self.counts_per_meter
                actual_right = actual_counts2 / self.counts_per_meter
                self.update_pose(actual_left, actual_right)
                
                print(f"  ✓ Movement complete")
                return True
            
            time.sleep(0.1)
        
        print("  ✗ Movement timeout")
        return False
    
    def get_pose(self):
        """Get current robot pose"""
        return self.x, self.y, math.degrees(self.theta)
    
    def reset_pose(self, x=0, y=0, theta_deg=0):
        """Reset robot pose to specified values"""
        self.x = x
        self.y = y
        self.theta = math.radians(theta_deg)
        print(f"Pose reset to ({x:.2f}, {y:.2f}, {theta_deg:.1f}°)")
    
    def move_sequence(self, waypoints, return_to_start_heading=True):
        """
        Move through a sequence of waypoints
        
        Args:
            waypoints: List of (x, y) tuples in meters
            return_to_start_heading: If True, return to original heading after sequence
            
        Returns:
            bool: True if all waypoints reached
        """
        print(f"\n=== WAYPOINT SEQUENCE ===")
        start_heading = self.theta
        print(f"Starting pose: ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)")
        
        for i, (x, y) in enumerate(waypoints):
            print(f"\nWaypoint {i+1}: ({x:.2f}, {y:.2f})")
            
            if not self.move_to_point(x, y):
                print(f"✗ Failed to reach waypoint {i+1}")
                return False
            
            time.sleep(1)  # Pause between waypoints
        
        # Return to original heading if requested
        if return_to_start_heading:
            angle_diff = start_heading - self.theta
            # Normalize to [-pi, pi]
            angle_diff = math.atan2(math.sin(angle_diff), math.cos(angle_diff))
            
            if abs(angle_diff) > 0.05:  # 3 degrees tolerance
                print(f"\nReturning to original heading: {math.degrees(angle_diff):.1f}°")
                if not self.turn_angle(angle_diff):
                    print("✗ Failed to return to original heading")
                    return False
        
        print(f"\n✓ All waypoints completed!")
        x, y, theta = self.get_pose()
        print(f"Final pose: ({x:.3f}, {y:.3f}, {theta:.3f}°)")
        return True
    
    def shutdown(self):
        """Shutdown motors"""
        self.motor1.stop()
        self.motor2.stop()
        time.sleep(0.5)
        self.motor1.disable()
        self.motor2.disable()
        L2DBMotorDriver.close_bus()


def main():
    controller = InverseKinematicsController()
    
    try:
        if not controller.setup():
            print("Setup failed!")
            return
        
        print("Inverse kinematics ready!")
        print("Starting demo in 3 seconds...")
        for i in range(3, 0, -1):
            print(f"{i}...")
            time.sleep(1)
        
        # Demo waypoints - square pattern
        waypoints = [
            (5, 0.0),    
            (5, 5),   
            (0.0, 5),   
            (0.0, 0.0),  
        ]
        
        controller.move_sequence(waypoints, return_to_start_heading=True)
        
        time.sleep(2)
        
    except KeyboardInterrupt:
        print("\nStopped by user")
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        controller.shutdown()


if __name__ == "__main__":
    main()