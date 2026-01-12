#!/usr/bin/env python3
"""
Robot Joystick Controller - Gamepad Control Interface
Controls dual motor robot with gamepad/joystick input
Uses L2DB Motor Driver for low-level CAN communication
"""

import pygame
import sys
import time
import math
from l2db_motor_driver import L2DBMotorDriver


class JoystickRobotController:
    """Joystick-controlled robot controller"""
    
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """
        Initialize joystick robot controller
        
        Args:
            interface: CAN interface type (default: 'socketcan')
            channel: CAN channel (default: 'can0')
            motor1_id: First motor node ID (second motor will be ID+1)
        """
        # Initialize pygame and joystick
        pygame.init()
        pygame.joystick.init()
        
        # Check for joysticks
        if pygame.joystick.get_count() == 0:
            raise RuntimeError("No gamepad detected! Please connect a gamepad.")
        
        # Initialize the first joystick
        self.gamepad = pygame.joystick.Joystick(0)
        self.gamepad.init()
        
        print(f"Gamepad detected: {self.gamepad.get_name()}")
        print(f"Axes: {self.gamepad.get_numaxes()}")
        print(f"Buttons: {self.gamepad.get_numbuttons()}")
        
        # Motor setup
        self.motor1_id = motor1_id
        self.motor2_id = motor1_id + 1
        
        # Create motor drivers
        self.motor1 = L2DBMotorDriver(interface, channel, self.motor1_id)
        self.motor2 = L2DBMotorDriver(interface, channel, self.motor2_id)
        
        # Control parameters
        self.max_speed = 50  # Maximum speed in RPM
        self.min_speed_threshold = 0.15  # Minimum joystick threshold to register movement
        self.max_deceleration = 5  # Maximum deceleration in rps/s
        self.min_deceleration = 0.9   # Minimum deceleration in rps/s (when not braking)
        
        # Robot state
        self.motors_initialized = False
        self.motors_enabled = False
        self.running = True
        self.emergency_stop = False
        self.current_deceleration = 0.9
        
        # Current motor speeds for smoothing
        self.current_left_speed = 0
        self.current_right_speed = 0
        
        # Button mapping
        self.button_map = {
            'initialize': 0,    # A button (Xbox) / X button (PS)
            'enable': 1,        # B button (Xbox) / Circle button (PS) 
            'disable': 2,       # X button (Xbox) / Square button (PS)
            'emergency': 3,     # Y button (Xbox) / Triangle button (PS)
            'speed_up': 4,      # Left bumper
            'speed_down': 5,    # Right bumper
            'status': 6,        # Back/Select button
            'clear_errors': 7,  # Menu button (if available)
            'exit': 8,          # Start/Options button
        }
        
        # Trigger mapping for analog braking
        self.left_trigger_axis = 2   # Left trigger analog axis
        self.right_trigger_axis = 5  # Right trigger analog axis
        
        print(f"Robot controller initialized")
        print(f"Motor 1 ID: {self.motor1_id}, Motor 2 ID: {self.motor2_id}")
        print(f"Max speed: {self.max_speed} RPM")
    
    def deadzone_filter(self, value, threshold=None):
        """
        Apply deadzone filtering to joystick input
        
        Args:
            value: Raw joystick value (-1.0 to 1.0)
            threshold: Deadzone threshold (default: self.min_speed_threshold)
            
        Returns:
            Filtered value
        """
        if threshold is None:
            threshold = self.min_speed_threshold
            
        if abs(value) < threshold:
            return 0.0
        
        # Scale the value to account for deadzone
        if value > 0:
            return (value - threshold) / (1.0 - threshold)
        else:
            return (value + threshold) / (1.0 - threshold)
    
    def calculate_motor_speeds(self, forward, turn):
        """
        Calculate left and right motor speeds from forward/turn inputs
        
        Args:
            forward: Forward/backward input (-1.0 to 1.0)
            turn: Left/right turn input (-1.0 to 1.0)
            
        Returns:
            tuple: (left_speed, right_speed) in RPM
        """
        # Apply deadzone filtering
        forward = self.deadzone_filter(forward)
        turn = self.deadzone_filter(turn)
        
        # Invert turn direction when going backward
        if forward < 0:
            turn = -turn
        
        # Reduce turn intensity by half for more controlled turning
        turn = turn * 0.5
        
        # Check if we're doing pure turning (no forward/backward movement)
        if abs(forward) < 0.1 and abs(turn) > 0.1:
            # Pure turning: motors spin in opposite directions
            left_speed = turn    # Left motor forward for right turn
            right_speed = -turn  # Right motor backward for right turn
        else:
            # Combined movement: tank drive calculation
            left_speed = forward + turn
            right_speed = forward - turn
        
        # Normalize if values exceed ±1.0
        max_magnitude = max(abs(left_speed), abs(right_speed))
        if max_magnitude > 1.0:
            left_speed /= max_magnitude
            right_speed /= max_magnitude
        
        # Convert to RPM
        left_rpm = -left_speed * self.max_speed  # Negative for left motor direction
        right_rpm = right_speed * self.max_speed
        
        return left_rpm, right_rpm
    
    
    def set_deceleration_from_brake(self, brake_amount):
        """
        Set deceleration value based on analog brake input
        
        Args:
            brake_amount: Brake intensity (0.0 to 1.0) from analog trigger
            
        Returns:
            bool: True if successful
        """
        if not self.motors_enabled:
            return False
        
        # Calculate deceleration based on analog brake amount
        # Linear interpolation between min and max deceleration
        target_deceleration = self.min_deceleration + (brake_amount * (self.max_deceleration - self.min_deceleration))
        
        # Only update if there's a significant change to avoid spam
        if abs(target_deceleration - self.current_deceleration) > 0.5:
            self.current_deceleration = target_deceleration
            
            # Convert rps/s to DEC format as per L2DB manual
            # Formula: [DEC] = [rps/s] * 256 * [Resolution] / 15625
            # Default resolution: 4096
            decel_dec = int(target_deceleration * 256 * 4096 / 15625)
            
            # Set deceleration for both motors using the L2DB SDO protocol
            motor1_ok = self.motor1.send_sdo_write(0x6084, 0x00, decel_dec, 4)
            time.sleep(0.01)
            motor2_ok = self.motor2.send_sdo_write(0x6084, 0x00, decel_dec, 4)
            
            return motor1_ok and motor2_ok
        
        return True
    
    def set_motor_speeds(self, left_rpm, right_rpm):
        """
        Set motor speeds
        
        Args:
            left_rpm: Left motor speed in RPM
            right_rpm: Right motor speed in RPM
            
        Returns:
            bool: True if successful
        """
        if not self.motors_enabled:
            return False
        
        if self.emergency_stop:
            left_rpm = 0
            right_rpm = 0
        
        # Send commands to motors
        motor1_ok = self.motor1.set_target_velocity_rpm(left_rpm)
        time.sleep(0.01)
        motor2_ok = self.motor2.set_target_velocity_rpm(right_rpm)
        
        return motor1_ok and motor2_ok
    
    def get_motor_currents(self):
        """
        Get actual current from both motors
        
        Returns:
            tuple: (current1, current2) in Arms or (None, None) if failed
        """
        try:
            # Read actual current from both motors (object address 0x607800)
            current1_response = self.motor1.send_sdo_read(0x6078, 0x00)
            time.sleep(0.05)
            current2_response = self.motor2.send_sdo_read(0x6078, 0x00)
            
            current1 = None
            current2 = None
            
            # Parse motor 1 current
            if current1_response and len(current1_response.data) >= 6:
                current1_dec = current1_response.data[4] | (current1_response.data[5] << 8)
                # Convert from signed 16-bit if necessary
                if current1_dec > 32767:
                    current1_dec -= 65536
                # Convert DEC to Arms using formula from manual
                # [Arms] = [DEC] / (1.414 * 2048 / Peak current)
                # For L2DB4830: Peak current = 30A
                current1 = current1_dec / (1.414 * 2048 / 30)
            
            # Parse motor 2 current
            if current2_response and len(current2_response.data) >= 6:
                current2_dec = current2_response.data[4] | (current2_response.data[5] << 8)
                # Convert from signed 16-bit if necessary
                if current2_dec > 32767:
                    current2_dec -= 65536
                # Convert DEC to Arms
                current2 = current2_dec / (1.414 * 2048 / 30)
            
            return current1, current2
            
        except Exception as e:
            print(f"Error reading motor currents: {e}")
            return None, None
    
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
        """Enable both motors"""
        if not self.motors_initialized:
            print("Please initialize motors first (press A button)")
            return False
            
        print("Enabling motors...")
        
        motor1_ok = self.motor1.enable()
        time.sleep(0.1)
        motor2_ok = self.motor2.enable()

        if motor1_ok and motor2_ok:
            print("✓ Motors enabled")
            self.motors_enabled = True
            return True
        else:
            print("✗ Failed to enable motors")
            return False
    
    def disable_motors(self):
        """Disable both motors"""
        print("Disabling motors...")
        
        motor1_ok = self.motor1.disable()
        time.sleep(0.1)
        motor2_ok = self.motor2.disable()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors disabled")
            self.motors_enabled = False
            self.current_left_speed = 0
            self.current_right_speed = 0
            return True
        else:
            print("✗ Failed to disable motors")
            return False
    
    def stop_robot(self):
        """Stop both motors immediately"""
        self.current_left_speed = 0
        self.current_right_speed = 0
        return self.set_motor_speeds(0, 0)
    
    def toggle_emergency_stop(self):
        """Toggle emergency stop state"""
        self.emergency_stop = not self.emergency_stop
        if self.emergency_stop:
            print("🚨 EMERGENCY STOP ACTIVATED")
            self.stop_robot()
        else:
            print("✓ Emergency stop deactivated")
    
    def get_status(self):
        """Get and display status of both motors"""
        print("Reading motor status...")
        
        status1 = self.motor1.get_status_word()
        time.sleep(0.1)
        status2 = self.motor2.get_status_word()
        
        velocity1 = self.motor1.get_actual_velocity()
        time.sleep(0.1)
        velocity2 = self.motor2.get_actual_velocity()
        
        print(f"Motor 1: Status: {hex(status1) if status1 else 'N/A'}, "
              f"Velocity: {velocity1 if velocity1 else 'N/A'} RPM, "
              f"Error: {'Yes' if self.motor1.has_error() else 'No'}")
        
        print(f"Motor 2: Status: {hex(status2) if status2 else 'N/A'}, "
              f"Velocity: {velocity2 if velocity2 else 'N/A'} RPM, "
              f"Error: {'Yes' if self.motor2.has_error() else 'No'}")
        
        return status1, status2
    
    def clear_errors(self):
        """Clear errors on both motors"""
        print("Clearing motor errors...")
        
        motor1_ok = self.motor1.clear_errors()
        time.sleep(0.1)
        motor2_ok = self.motor2.clear_errors()
        
        if motor1_ok and motor2_ok:
            print("✓ Errors cleared")
        else:
            print("✗ Failed to clear errors")
        
        return motor1_ok and motor2_ok
    
    def print_help(self):
        """Print help message"""
        print("\n" + "="*60)
        print("ROBOT JOYSTICK CONTROL")
        print("="*60)
        print("Movement Controls:")
        print("  Left Stick Y-axis   - Forward/Backward")
        print("  Left Stick X-axis   - Turn Left/Right")
        print("  Right Stick         - Alternative control")
        print()
        print("Button Controls:")
        print("  A / X (PS)          - Initialize Motors")
        print("  B / Circle (PS)     - Enable Motors")
        print("  X / Square (PS)     - Disable Motors")
        print("  Y / Triangle (PS)   - Emergency Stop")
        print("  Left Bumper         - Increase Max Speed")
        print("  Right Bumper        - Decrease Max Speed")
        print("  Back/Select         - Get Status")
        print("  Menu (if available) - Clear Errors")
        print("  Start/Options       - Exit Program")
        print()
        print("Analog Controls:")
        print("  Left Trigger        - Analog Braking (progressive)")
        print("  Right Trigger       - Analog Braking (progressive)")
        print("  Left Stick Y        - Forward/Backward")
        print("  Left Stick X        - Turn Left/Right")
        print()
        print("Speed Controls:")
        print("  Left Bumper         - Increase Max Speed")
        print("  Right Bumper        - Decrease Max Speed")
        print("="*60)
        print(f"Max Speed: {self.max_speed} RPM")
        print(f"Motors Initialized: {'Yes' if self.motors_initialized else 'No'}")
        print(f"Motors Enabled: {'Yes' if self.motors_enabled else 'No'}")
        print(f"Emergency Stop: {'ACTIVE' if self.emergency_stop else 'Inactive'}")
        print("Braking System:")
        print(f"Min Deceleration: {self.min_deceleration} rps/s (no brake)")
        print(f"Max Deceleration: {self.max_deceleration} rps/s (full brake)")
        print(f"Current Deceleration: {self.current_deceleration:.1f} rps/s")
        print("="*60)
    
    def handle_button_press(self, button):
        """Handle button press events"""
        if button == self.button_map.get('initialize', 0):
            self.initialize_motors()
        elif button == self.button_map.get('enable', 1):
            self.enable_motors()
        elif button == self.button_map.get('disable', 2):
            self.disable_motors()
        elif button == self.button_map.get('emergency', 3):
            self.toggle_emergency_stop()
        elif button == self.button_map.get('speed_up', 4):
            if self.max_speed < 250:
                self.max_speed += 10
                print(f"Max speed increased to {self.max_speed} RPM")
        elif button == self.button_map.get('speed_down', 5):
            if self.max_speed > 10:
                self.max_speed -= 10
                print(f"Max speed decreased to {self.max_speed} RPM")
        elif button == self.button_map.get('status', 6):
            self.get_status()
        elif button == self.button_map.get('clear_errors', 7):
            self.clear_errors()
        elif button == self.button_map.get('exit', 8):
            print("Exit button pressed")
            self.running = False
        else:
            print(f"Unmapped button pressed: {button}")
    
    def run(self):
        """Main control loop"""
        print("Robot Joystick Control Started")
        print("Press Start/Options button to exit")
        self.print_help()
        
        clock = pygame.time.Clock()
        last_button_time = {}  # Track button press timing to avoid spam
        
        try:
            while self.running:
                pygame.event.pump()
                
                # Handle button presses (with debouncing)
                current_time = time.time()
                for i in range(self.gamepad.get_numbuttons()):
                    if self.gamepad.get_button(i):
                        if i not in last_button_time or current_time - last_button_time[i] > 0.3:
                            self.handle_button_press(i)
                            last_button_time[i] = current_time
                
                # Read joystick axes
                left_x = self.gamepad.get_axis(0)   # Left stick horizontal
                left_y = -self.gamepad.get_axis(1)  # Left stick vertical (inverted)
                
                # Read analog triggers for braking
                left_trigger = max(0, self.gamepad.get_axis(self.left_trigger_axis))   # Left trigger (0.0 to 1.0)
                right_trigger = max(0, self.gamepad.get_axis(self.right_trigger_axis)) # Right trigger (0.0 to 1.0)
                
                # Use the maximum trigger value for braking
                brake_amount = max(left_trigger, right_trigger)
                
                # Calculate motor speeds from joystick input
                forward = left_y
                turn = left_x
                
                # Calculate target speeds without braking
                target_left, target_right = self.calculate_motor_speeds(forward, turn)
                
                # Handle continuous analog braking
                self.set_deceleration_from_brake(brake_amount)
                                
                # Send speeds to motors
                self.set_motor_speeds(target_left, target_right)

                # Debug output (only when there's significant input)
                if abs(forward) > 0.1 or abs(turn) > 0.1 or brake_amount > 0.1:
                    # Get motor currents for display
                    current1, current2 = self.get_motor_currents()
                    
                    brake_pct = int(brake_amount * 100)
                    decel_val = self.current_deceleration
                    
                    current_str = ""
                    if current1 is not None and current2 is not None:
                        current_str = f"Currents: L={current1:.2f}A, R={current2:.2f}A | "
                    
                    print(f"Input: F={forward:.2f}, T={turn:.2f}, Brake={brake_pct}% (Decel={decel_val:.1f}) | "
                          f"{current_str}Speeds: L={target_left}, R=                                                                {target_right}")
                    
                clock.tick(60)
                
        except KeyboardInterrupt:
            print("\nInterrupted by user")
        
        # Cleanup
        print("Shutting down robot...")
        # Reset deceleration to minimum before shutdown
        self.set_deceleration_from_brake(0.0)
        self.stop_robot()
        time.sleep(0.5)
        self.disable_motors()
    
    def close(self):
        """Close connections"""
        pygame.quit()
        L2DBMotorDriver.close_bus()


def main():
    """Main function"""
    # Configuration
    CAN_INTERFACE = 'socketcan'  # Use 'socketcan' for Linux
    CAN_CHANNEL = 'can0'         # CAN interface name
    MOTOR1_ID = 1                # First motor node ID (second motor will be ID+1)
    
    robot = None
    
    try:
        # Create joystick robot controller
        robot = JoystickRobotController(
            interface=CAN_INTERFACE,
            channel=CAN_CHANNEL,
            motor1_id=MOTOR1_ID
        )
        
        # Run main control loop
        robot.run()
        
    except RuntimeError as e:
        print(f"Error: {e}")
        print("Make sure a gamepad is connected and try again.")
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
        print("Robot joystick controller closed")


if __name__ == "__main__":
    main()