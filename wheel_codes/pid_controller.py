#!/usr/bin/env python3
"""
PID Robot Controller
Handles robot movement with PID control for accurate speed and positioning
"""

import time
import threading
import queue
import math
from dataclasses import dataclass
from typing import Optional
from l2db_motor_driver import L2DBMotorDriver
from keyboard_control import RobotCommand, KeyboardInputHandler


@dataclass
class PIDController:
    """PID Controller implementation"""
    kp: float = 1.0      # Proportional gain
    ki: float = 0.1      # Integral gain  
    kd: float = 0.5      # Derivative gain
    
    def __post_init__(self):
        self.previous_error = 0.0
        self.integral = 0.0
        self.last_time = time.time()
    
    def update(self, setpoint: float, measured_value: float) -> float:
        """
        Update PID controller
        
        Args:
            setpoint: Desired value
            measured_value: Current measured value
            
        Returns:
            float: Control output
        """
        current_time = time.time()
        dt = current_time - self.last_time
        
        if dt <= 0.0:
            dt = 0.01  # Minimum time step
        
        # Calculate error
        error = setpoint - measured_value
        
        # Proportional term
        proportional = self.kp * error
        
        # Integral term
        self.integral += error * dt
        # Prevent integral windup
        self.integral = max(-100, min(100, self.integral))
        integral = self.ki * self.integral
        
        # Derivative term
        derivative = self.kd * (error - self.previous_error) / dt
        
        # Calculate output
        output = proportional + integral + derivative
        
        # Update for next iteration
        self.previous_error = error
        self.last_time = current_time
        
        return output
    
    def reset(self):
        """Reset PID controller state"""
        self.previous_error = 0.0
        self.integral = 0.0
        self.last_time = time.time()


class PIDRobotController:
    """Robot controller with PID control for precise movement"""
    
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """
        Initialize PID robot controller
        
        Args:
            interface: CAN interface type
            channel: CAN channel
            motor1_id: First motor node ID (second motor will be ID+1)
        """
        self.motor1_id = motor1_id
        self.motor2_id = motor1_id + 1
        
        # Create motor drivers
        self.motor1 = L2DBMotorDriver(interface, channel, self.motor1_id)
        self.motor2 = L2DBMotorDriver(interface, channel, self.motor2_id)
        
        # PID controllers for each motor
        self.motor1_pid = PIDController(kp=0.8, ki=0.01, kd=0.1)
        self.motor2_pid = PIDController(kp=0.8, ki=0.01, kd=0.1)
        
        # Robot state
        self.motors_initialized = False
        self.motors_enabled = False
        self.running = True
        
        # Movement parameters
        self.current_speed = 10  # RPM
        self.max_speed = 100
        self.min_speed = 1
        
        # Target velocities for each motor
        self.motor1_target = 0.0
        self.motor2_target = 0.0
        
        # Control loop parameters
        self.control_frequency = 50  # Hz
        self.control_thread = None
        self.control_lock = threading.Lock()
        
        print(f"PID Robot controller initialized")
        print(f"Motor 1 ID: {self.motor1_id}, Motor 2 ID: {self.motor2_id}")
        print(f"Control frequency: {self.control_frequency} Hz")
    
    def initialize_motors(self):
        """Initialize both motors"""
        print("Initializing motors...")
        
        motor1_ok = self.motor1.initialize()
        time.sleep(0.2)
        motor2_ok = self.motor2.initialize()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors initialized successfully")
            self.motors_initialized = True
            return True
        else:
            print(f"✗ Motor initialization failed")
            print(f"  Motor 1: {'OK' if motor1_ok else 'FAIL'}")
            print(f"  Motor 2: {'OK' if motor2_ok else 'FAIL'}")
            return False
    
    def enable_motors(self):
        """Enable both motors and start control loop"""
        if not self.motors_initialized:
            print("Please initialize motors first")
            return False
            
        print("Enabling motors...")
        
        motor1_ok = self.motor1.enable()
        time.sleep(0.1)
        motor2_ok = self.motor2.enable()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors enabled")
            self.motors_enabled = True
            self.start_control_loop()
            return True
        else:
            print("✗ Failed to enable motors")
            return False
    
    def disable_motors(self):
        """Disable both motors and stop control loop"""
        print("Disabling motors...")
        
        self.stop_control_loop()
        
        motor1_ok = self.motor1.disable()
        time.sleep(0.1)
        motor2_ok = self.motor2.disable()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors disabled")
            self.motors_enabled = False
            return True
        else:
            print("✗ Failed to disable motors")
            return False
    
    def set_target_velocities(self, motor1_rpm: float, motor2_rpm: float):
        """
        Set target velocities for both motors
        
        Args:
            motor1_rpm: Target RPM for motor 1 (left wheel)
            motor2_rpm: Target RPM for motor 2 (right wheel)
        """
        with self.control_lock:
            self.motor1_target = max(-self.max_speed, min(self.max_speed, motor1_rpm))
            self.motor2_target = max(-self.max_speed, min(self.max_speed, motor2_rpm))
    
    def stop_robot(self):
        """Stop both motors"""
        print("Stopping robot")
        self.set_target_velocities(0, 0)
        # Reset PID controllers
        self.motor1_pid.reset()
        self.motor2_pid.reset()
    
    def move_forward(self, speed_rpm: float):
        """Move robot forward"""
        print(f"Moving forward at {speed_rpm} RPM")
        # Forward: motor1 = -rpm (left wheel), motor2 = +rpm (right wheel)
        self.set_target_velocities(-speed_rpm, speed_rpm)
    
    def move_backward(self, speed_rpm: float):
        """Move robot backward"""
        print(f"Moving backward at {speed_rpm} RPM")
        # Backward: motor1 = +rpm, motor2 = -rpm
        self.set_target_velocities(speed_rpm, -speed_rpm)
    
    def turn_left(self, speed_rpm: float):
        """Turn robot left (gentle turn)"""
        print(f"Turning left at {speed_rpm} RPM")
        # Left turn: left wheel slower, right wheel normal speed
        turn_speed = speed_rpm * 0.3  # 30% speed for inner wheel
        self.set_target_velocities(-turn_speed, speed_rpm)
    
    def turn_right(self, speed_rpm: float):
        """Turn robot right (gentle turn)"""
        print(f"Turning right at {speed_rpm} RPM")
        # Right turn: left wheel normal speed, right wheel slower
        turn_speed = speed_rpm * 0.3  # 30% speed for inner wheel
        self.set_target_velocities(-speed_rpm, turn_speed)
    
    def spin_left(self, speed_rpm: float):
        """Spin robot left in place"""
        print(f"Spinning left at {speed_rpm} RPM")
        # Spin left: both wheels same direction
        self.set_target_velocities(speed_rpm, speed_rpm)
    
    def spin_right(self, speed_rpm: float):
        """Spin robot right in place"""
        print(f"Spinning right at {speed_rpm} RPM")
        # Spin right: both wheels opposite directions
        self.set_target_velocities(-speed_rpm, -speed_rpm)
    
    def control_loop(self):
        """Main PID control loop"""
        print("PID control loop started")
        
        while self.running and self.motors_enabled:
            try:
                # Read actual velocities
                actual_vel1 = self.motor1.get_actual_velocity()
                actual_vel2 = self.motor2.get_actual_velocity()
                
                if actual_vel1 is None or actual_vel2 is None:
                    time.sleep(1.0 / self.control_frequency)
                    continue
                
                with self.control_lock:
                    target1 = self.motor1_target
                    target2 = self.motor2_target
                
                # Calculate PID outputs
                pid_output1 = self.motor1_pid.update(target1, actual_vel1)
                pid_output2 = self.motor2_pid.update(target2, actual_vel2)
                
                # Apply PID corrections
                corrected_rpm1 = target1 + pid_output1
                corrected_rpm2 = target2 + pid_output2
                
                # Clamp to motor limits
                corrected_rpm1 = max(-self.max_speed, min(self.max_speed, corrected_rpm1))
                corrected_rpm2 = max(-self.max_speed, min(self.max_speed, corrected_rpm2))
                
                # Send corrected velocities to motors
                self.motor1.set_target_velocity_rpm(int(corrected_rpm1))
                time.sleep(0.01)  # Small delay between motor commands
                self.motor2.set_target_velocity_rpm(int(corrected_rpm2))
                
                # Debug output (uncomment for debugging)
                # if abs(target1) > 0 or abs(target2) > 0:
                #     print(f"M1: T={target1:6.1f} A={actual_vel1:6.1f} C={corrected_rpm1:6.1f} | "
                #           f"M2: T={target2:6.1f} A={actual_vel2:6.1f} C={corrected_rpm2:6.1f}")
                
            except Exception as e:
                print(f"Control loop error: {e}")
            
            time.sleep(1.0 / self.control_frequency)
        
        print("PID control loop stopped")
    
    def start_control_loop(self):
        """Start the PID control loop in a separate thread"""
        if self.control_thread is None or not self.control_thread.is_alive():
            self.control_thread = threading.Thread(target=self.control_loop)
            self.control_thread.daemon = True
            self.control_thread.start()
    
    def stop_control_loop(self):
        """Stop the PID control loop"""
        # The control loop will stop when motors_enabled becomes False
        pass
    
    def get_status(self):
        """Get and display status of both motors"""
        print("Reading motor status...")
        
        status1 = self.motor1.get_status_word()
        time.sleep(0.1)
        status2 = self.motor2.get_status_word()
        
        velocity1 = self.motor1.get_actual_velocity()
        time.sleep(0.1)
        velocity2 = self.motor2.get_actual_velocity()
        
        print(f"Motor 1:")
        print(f"  Status: {hex(status1) if status1 else 'N/A'}")
        print(f"  Actual Velocity: {velocity1 if velocity1 else 'N/A'} RPM")
        print(f"  Target Velocity: {self.motor1_target:.1f} RPM")
        print(f"  Error: {'Yes' if self.motor1.has_error() else 'No'}")
        
        print(f"Motor 2:")
        print(f"  Status: {hex(status2) if status2 else 'N/A'}")
        print(f"  Actual Velocity: {velocity2 if velocity2 else 'N/A'} RPM")
        print(f"  Target Velocity: {self.motor2_target:.1f} RPM")
        print(f"  Error: {'Yes' if self.motor2.has_error() else 'No'}")
        
        return status1, status2
    
    def clear_errors(self):
        """Clear errors on both motors"""
        print("Clearing motor errors...")
        
        motor1_ok = self.motor1.clear_errors()
        time.sleep(0.1)
        motor2_ok = self.motor2.clear_errors()
        
        if motor1_ok and motor2_ok:
            print("✓ Errors cleared")
            # Reset PID controllers after clearing errors
            self.motor1_pid.reset()
            self.motor2_pid.reset()
        else:
            print("✗ Failed to clear errors")
        
        return motor1_ok and motor2_ok
    
    def process_command(self, command_data):
        """
        Process command from keyboard input handler
        
        Args:
            command_data: Dictionary containing command and parameters
        """
        command = command_data['command']
        speed = command_data.get('speed', self.current_speed)
        
        if command == RobotCommand.STOP:
            self.stop_robot()
        elif command == RobotCommand.FORWARD:
            self.move_forward(speed)
        elif command == RobotCommand.BACKWARD:
            self.move_backward(speed)
        elif command == RobotCommand.TURN_LEFT:
            self.turn_left(speed)
        elif command == RobotCommand.TURN_RIGHT:
            self.turn_right(speed)
        elif command == RobotCommand.SPIN_LEFT:
            self.spin_left(speed)
        elif command == RobotCommand.SPIN_RIGHT:
            self.spin_right(speed)
        elif command == RobotCommand.INCREASE_SPEED:
            self.current_speed = speed
        elif command == RobotCommand.DECREASE_SPEED:
            self.current_speed = speed
        elif command == RobotCommand.INITIALIZE:
            self.initialize_motors()
        elif command == RobotCommand.ENABLE:
            self.enable_motors()
        elif command == RobotCommand.DISABLE:
            self.disable_motors()
        elif command == RobotCommand.STATUS:
            self.get_status()
        elif command == RobotCommand.CLEAR_ERRORS:
            self.clear_errors()
        elif command == RobotCommand.EXIT:
            self.running = False
    
    def run_with_keyboard(self):
        """Run robot controller with keyboard input"""
        # Create command queue
        command_queue = queue.Queue(maxsize=10)
        
        # Create and start keyboard input handler
        input_handler = KeyboardInputHandler(command_queue)
        input_thread = threading.Thread(target=input_handler.run)
        input_thread.daemon = True
        input_thread.start()
        
        print("PID Robot Controller with Keyboard Input")
        print("Press 'h' for help, 'x' to exit")
        
        try:
            while self.running and input_thread.is_alive():
                try:
                    command_data = command_queue.get(timeout=0.1)
                    self.process_command(command_data)
                    
                    if command_data['command'] == RobotCommand.EXIT:
                        break
                        
                except queue.Empty:
                    continue
        except KeyboardInterrupt:
            print("\nInterrupted by user")
            input_handler.running = False
            self.running = False
        
        # Cleanup
        print("Shutting down robot...")
        self.stop_robot()
        time.sleep(0.5)
        self.disable_motors()
        
        # Wait for input thread
        input_thread.join(timeout=1.0)
    
    def close(self):
        """Close CAN bus connection"""
        self.running = False
        time.sleep(0.2)  # Give control loop time to stop
        L2DBMotorDriver.close_bus()


def main():
    """Main function"""
    # Configuration
    CAN_INTERFACE = 'socketcan'
    CAN_CHANNEL = 'can0'
    MOTOR1_ID = 1
    
    robot = None
    
    try:
        # Create PID robot controller
        robot = PIDRobotController(
            interface=CAN_INTERFACE,
            channel=CAN_CHANNEL,
            motor1_id=MOTOR1_ID
        )
        
        # Run with keyboard input
        robot.run_with_keyboard()
        
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if robot:
            try:
                robot.close()
            except:
                pass
        print("PID Robot controller closed")


if __name__ == "__main__":
    main()