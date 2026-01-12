#!/usr/bin/env python3
"""
Proper Differential Drive Inverse Kinematics
Uses direct wheel velocity calculations for smooth motion
"""

import time
import math
import matplotlib.pyplot as plt
from l2db_motor_driver import L2DBMotorDriver


class DifferentialDriveController:
    """Proper differential drive controller using kinematics formulas"""
    
    def __init__(self):
        # Robot parameters
        self.wheel_diameter = 0.243  # 24.3cm wheels
        self.wheel_base = 0.53      # 59.75cm base (L)
        self.wheel_radius = self.wheel_diameter / 2.0
        self.encoder_resolution = 4096
        
        # Calculate counts per meter
        wheel_circumference = math.pi * self.wheel_diameter
        self.counts_per_meter = self.encoder_resolution / wheel_circumference
        self.counts_per_radian = self.counts_per_meter * self.wheel_base / 2.0
        
        # Create motor drivers
        self.motor1 = L2DBMotorDriver('socketcan', 'can0', 1)  # Left wheel
        self.motor2 = L2DBMotorDriver('socketcan', 'can0', 2)  # Right wheel
        
        # Robot pose and trajectory logging
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        # Data logging for plotting
        self.trajectory_x = [0.0]
        self.trajectory_y = [0.0]
        self.trajectory_theta = [0.0]
        
        # Control parameters
        self.max_linear_vel = 0.83   # 3 km/h
        self.max_angular_vel = 0.3  # 0.3 rad/s max
        self.position_tolerance = 0.01 # 1 cm
        self.angle_tolerance = 0.017    # 1 degrees

        print(f"Differential Drive Robot")
        print(f"Wheels: {self.wheel_diameter*100:.1f}cm, Base: {self.wheel_base*100:.0f}cm")
        print(f"Max speeds: {self.max_linear_vel:.1f}m/s linear, {math.degrees(self.max_angular_vel):.0f}°/s angular")
    
    def setup(self):
        """Setup motors for velocity control"""
        print("Setting up differential drive control...")
        
        # Initialize motors
        if not (self.motor1.initialize() and self.motor2.initialize()):
            return False
        
        # Use speed mode for real-time control
        if not (self.motor1.set_operation_mode(3) and self.motor2.set_operation_mode(3)):
            return False
        
        # Set acceleration for smooth motion
        self.motor1.set_acceleration(2.0)
        self.motor2.set_acceleration(2.0)
        self.motor1.set_deceleration(2.0)
        self.motor2.set_deceleration(2.0)

        # Enable motors
        if not (self.motor1.enable() and self.motor2.enable()):
            return False
        
        time.sleep(0.5)
        
        if self.motor1.has_error() or self.motor2.has_error():
            print("Motors have errors!")
            return False
        
        print("✓ Differential drive ready")
        return True
    
    def differential_drive_ik(self, v_x, omega):
        """
        Differential drive inverse kinematics
        
        Args:
            v_x: Linear velocity (m/s)
            omega: Angular velocity (rad/s)
            
        Returns:
            (v_left, v_right): Left and right wheel velocities (m/s)
        """
        # Differential drive kinematics formulas:
        # v_left = v_x - (omega * L) / 2
        # v_right = v_x + (omega * L) / 2
        # where L is the wheelbase
        
        v_left = v_x - (omega * self.wheel_base) / 2.0
        v_right = v_x + (omega * self.wheel_base) / 2.0
        
        return v_left, v_right
    
    def wheel_velocity_to_rpm(self, velocity_ms):
        """Convert wheel velocity from m/s to RPM"""
        # RPM = (velocity_m/s) / (wheel_circumference_m) * 60
        wheel_circumference = math.pi * self.wheel_diameter
        rpm = (velocity_ms / wheel_circumference) * 60.0
        return rpm
    
    def set_wheel_velocities(self, v_left, v_right):
        """
        Set wheel velocities in m/s
        
        Args:
            v_left: Left wheel velocity (m/s)
            v_right: Right wheel velocity (m/s)
        """
        # Convert to RPM
        rpm_left = self.wheel_velocity_to_rpm(v_left)
        rpm_right = self.wheel_velocity_to_rpm(v_right)
        
        # Set motor velocities (left motor negative for forward motion)
        self.motor1.set_target_velocity_rpm(-rpm_left)   # Left wheel
        self.motor2.set_target_velocity_rpm(rpm_right)   # Right wheel
    
    def set_robot_velocity(self, v_x, omega):
        """
        Set robot velocity using differential drive kinematics
        
        Args:
            v_x: Linear velocity (m/s)
            omega: Angular velocity (rad/s)
        """
        # Apply velocity limits
        v_x = max(-self.max_linear_vel, min(self.max_linear_vel, v_x))
        omega = max(-self.max_angular_vel, min(self.max_angular_vel, omega))
        
        # Calculate wheel velocities
        v_left, v_right = self.differential_drive_ik(v_x, omega)
        
        # Set wheel velocities
        self.set_wheel_velocities(v_left, v_right)
    
    def update_odometry(self):
        """Update robot pose using wheel encoder data"""
        # Get wheel velocities from encoders
        vel_left_rpm = self.motor1.get_actual_velocity_rpm() or 0
        vel_right_rpm = self.motor2.get_actual_velocity_rpm() or 0
        
        # Convert to m/s (remember left motor is negative)
        wheel_circumference = math.pi * self.wheel_diameter
        v_left = -(vel_left_rpm / 60.0) * wheel_circumference
        v_right = (vel_right_rpm / 60.0) * wheel_circumference
        
        # Differential drive forward kinematics:
        # v_x = (v_left + v_right) / 2
        # omega = (v_right - v_left) / L
        
        v_x = (v_left + v_right) / 2.0
        omega = (v_right - v_left) / self.wheel_base
        
        # Update pose (simple Euler integration for small dt)
        dt = 0.1  # Assume 10Hz update rate
        
        self.x += v_x * math.cos(self.theta) * dt
        self.y += v_x * math.sin(self.theta) * dt
        self.theta += omega * dt
        
        # Normalize angle
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))
        
        # Log trajectory
        self.trajectory_x.append(self.x)
        self.trajectory_y.append(self.y)
        self.trajectory_theta.append(self.theta)
        
        return v_x, omega
    
    def move_to_point(self, target_x, target_y, timeout=30):
        """
        Move to target point using continuous velocity control
        
        Args:
            target_x: Target X coordinate (m)
            target_y: Target Y coordinate (m)
            timeout: Maximum time
            
        Returns:
            bool: True if successful
        """
        print(f"\nMoving to ({target_x:.2f}, {target_y:.2f})")
        print(f"Current pose: ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)")
        
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            # Calculate error
            dx = target_x - self.x
            dy = target_y - self.y
            distance = math.sqrt(dx*dx + dy*dy)
            
            # Check if reached target
            if distance < self.position_tolerance:
                self.set_robot_velocity(0, 0)  # Stop
                print(f"✓ Reached target! Final pose: ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)")
                return True
            
            # Calculate desired heading to target
            target_angle = math.atan2(dy, dx)
            angle_error = target_angle - self.theta
            
            # Normalize angle error to [-pi, pi]
            angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))
            
            # Control law: proportional control
            # Linear velocity proportional to distance (but reduce if large angle error)
            k_linear = 0.8  # Linear gain
            k_angular = 5  # Angular gain

            # Reduce linear velocity when turning
            #angle_factor = max(0.1, 1.0 - abs(angle_error) / math.pi)
            #v_x = k_linear * distance * angle_factor
            #omega = k_angular * angle_error
            
            if abs(angle_error) > math.radians(15):  # 15° threshold
                v_x = 0.0
                omega = k_angular * angle_error
            else:
            # Go forward while adjusting heading
                angle_factor = max(0.1, 1.0 - abs(angle_error) / math.pi)
                v_x = k_linear * distance * angle_factor
                omega = k_angular * angle_error


            # Apply velocity limits
            v_x = max(-self.max_linear_vel, min(self.max_linear_vel, v_x))
            omega = max(-self.max_angular_vel, min(self.max_angular_vel, omega))
            
            # Set robot velocity
            self.set_robot_velocity(v_x, omega)
            
            # Update odometry
            actual_vx, actual_omega = self.update_odometry()
            
            # Progress update
            if int(time.time() - start_time) % 2 == 0:
                print(f"  Distance: {distance:.2f}m, Angle error: {math.degrees(angle_error):.1f}°, "
                      f"Vel: {actual_vx:.2f}m/s, {math.degrees(actual_omega):.1f}°/s")
            
            time.sleep(0.05)
        
        self.set_robot_velocity(0, 0)  # Stop on timeout
        print(f"✗ Timeout reaching ({target_x:.2f}, {target_y:.2f})")
        return False
    
    def turn_to_heading(self, target_heading_deg, timeout=15):
        """
        Turn to specific heading
        
        Args:
            target_heading_deg: Target heading in degrees
            timeout: Maximum time
            
        Returns:
            bool: True if successful
        """
        target_theta = math.radians(target_heading_deg)
        print(f"Turning to {target_heading_deg:.1f}°")
        
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            angle_error = target_theta - self.theta
            angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))
            
            if abs(angle_error) < self.angle_tolerance:
                self.set_robot_velocity(0, 0)
                print(f"✓ Heading reached: {math.degrees(self.theta):.1f}°")
                return True
            
            # Pure rotation: v_x = 0, omega proportional to error
            omega = 3 * angle_error
            omega = max(-self.max_angular_vel, min(self.max_angular_vel, omega))
            
            self.set_robot_velocity(0, omega)
            self.update_odometry()
            
            time.sleep(0.05)
        
        self.set_robot_velocity(0, 0)
        print(f"✗ Timeout turning to {target_heading_deg:.1f}°")
        return False
    
    def move_sequence(self, waypoints, final_heading_deg=None):
        """
        Move through waypoint sequence with proper differential drive control
        
        Args:
            waypoints: List of (x, y) tuples
            final_heading_deg: Final heading in degrees (None = no final turn)
            
        Returns:
            bool: True if successful
        """
        print(f"\n=== DIFFERENTIAL DRIVE SEQUENCE ===")
        print(f"Starting pose: ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)")
        
        for i, (x, y) in enumerate(waypoints):
            print(f"\nWaypoint {i+1}: ({x:.2f}, {y:.2f})")
            
            if not self.move_to_point(x, y):
                print(f"✗ Failed to reach waypoint {i+1}")
                return False
            
            time.sleep(1)
        
        # Final heading if specified
        if final_heading_deg is not None:
            print(f"\nFinal turn to {final_heading_deg:.1f}°")
            if not self.turn_to_heading(final_heading_deg):
                print("✗ Failed to reach final heading")
                return False
        
        print(f"\n✓ Sequence completed!")
        print(f"Final pose: ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.theta):.1f}°)")
        return True
    
    def plot_trajectory(self, waypoints=None):
        """Plot robot trajectory and waypoints"""
        plt.figure(figsize=(10, 8))
        
        # Plot trajectory
        plt.plot(self.trajectory_x, self.trajectory_y, 'b-', linewidth=2, label='Robot Path')
        
        # Plot waypoints if provided
        if waypoints:
            wx, wy = zip(*waypoints)
            plt.plot(wx, wy, 'ro', markersize=8, label='Waypoints')
            for i, (x, y) in enumerate(waypoints):
                plt.annotate(f'W{i+1}', (x, y), xytext=(5, 5), textcoords='offset points')
        
        # Plot start and end
        plt.plot(self.trajectory_x[0], self.trajectory_y[0], 'go', markersize=10, label='Start')
        plt.plot(self.trajectory_x[-1], self.trajectory_y[-1], 'rs', markersize=10, label='End')
        
        # Robot orientation at key points
        step = max(1, len(self.trajectory_x) // 20)  # Show ~20 orientation arrows
        for i in range(0, len(self.trajectory_x), step):
            x, y, theta = self.trajectory_x[i], self.trajectory_y[i], self.trajectory_theta[i]
            dx, dy = 0.1 * math.cos(theta), 0.1 * math.sin(theta)
            plt.arrow(x, y, dx, dy, head_width=0.05, head_length=0.03, fc='red', ec='red', alpha=0.7)
        
        plt.grid(True, alpha=0.3)
        plt.axis('equal')
        plt.xlabel('X (meters)')
        plt.ylabel('Y (meters)')
        plt.title('Robot Trajectory (Encoder-based Odometry)')
        plt.legend()
        plt.tight_layout()
        plt.show()
    
    def stop(self):
        """Stop robot"""
        self.set_robot_velocity(0, 0)
    
    def shutdown(self):
        """Shutdown motors"""
        self.stop()
        time.sleep(0.5)
        self.motor1.disable()
        self.motor2.disable()
        L2DBMotorDriver.close_bus()


def main():
    robot = DifferentialDriveController()
    
    try:
        if not robot.setup():
            print("Setup failed!")
            return
        
        print("Differential drive ready!")
        print("Starting demo in 3 seconds...")
        for i in range(3, 0, -1):
            print(f"{i}...")
            time.sleep(1)
        
        # Demo: Square path with proper kinematics
        waypoints = [
            (0.5, 0.0),    # Forward 0.5m
            (0.5, 0.5),    # Left 0.5m
            (0.0, 0.5),    # Backward 0.5m
            (0.0, 0.0),
        ]
        
        robot.move_sequence(waypoints, final_heading_deg=0)
        
        # Plot the trajectory
        print("\nGenerating trajectory plot...")
        robot.plot_trajectory(waypoints)
        
        time.sleep(2)
        
    except KeyboardInterrupt:
        print("\nStopped by user")
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        robot.shutdown()


if __name__ == "__main__":
    main()