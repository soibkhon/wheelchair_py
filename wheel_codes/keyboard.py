#!/usr/bin/env python3
"""
L2DB Series Dual Motor Control via CAN Bus with Keyboard Control
Controls two motors via CANopen SDO protocol for robot movement
Motor 2 ID = Motor 1 ID + 1

Keyboard Controls:
- Arrow Keys: Move robot (Forward/Backward/Left/Right)
- W/A/S/D: Alternative movement keys
- Space: Stop robot
- +/-: Increase/Decrease speed
- Q: Quit program
- I: Initialize motors
- E: Enable motors
- D: Disable motors
- Status: Show motor status
"""

import can
import time
import struct
import sys
import select
import termios
import tty


class L2DBMotorController:
    def __init__(self, interface='socketcan', channel='can0', node_id=1):
        """
        Initialize CAN bus connection
        
        Args:
            interface: CAN interface type (default: 'socketcan')
            channel: CAN channel (default: 'can0')
            node_id: Motor node ID (default: 1)
        """
        self.node_id = node_id
        self.tx_cob_id = 0x600 + node_id  # SDO Transmit COB-ID
        self.rx_cob_id = 0x580 + node_id  # SDO Receive COB-ID
        
        # Initialize CAN bus (shared between motors)
        if not hasattr(L2DBMotorController, '_bus_instance'):
            try:
                L2DBMotorController._bus_instance = can.interface.Bus(interface=interface, channel=channel)
                print(f"CAN bus initialized on {channel}")
            except Exception as e:
                print(f"Failed to initialize CAN bus: {e}")
                raise
        
        self.bus = L2DBMotorController._bus_instance
    
    def send_sdo_write(self, index, subindex, data, data_size):
        """
        Send SDO write command
        
        Args:
            index: Object index (16-bit)
            subindex: Object subindex (8-bit)
            data: Data to write (up to 4 bytes)
            data_size: Size of data (1, 2, or 4 bytes)
        """
        # Determine command specifier based on data size
        cmd_map = {1: 0x2F, 2: 0x2B, 4: 0x23}
        cmd = cmd_map.get(data_size, 0x23)
        
        # Prepare message data
        msg_data = [0] * 8
        msg_data[0] = cmd
        msg_data[1] = index & 0xFF        # Index LSB
        msg_data[2] = (index >> 8) & 0xFF # Index MSB
        msg_data[3] = subindex
        
        # Add data bytes (little-endian)
        for i in range(data_size):
            msg_data[4 + i] = (data >> (i * 8)) & 0xFF
        
        # Send message
        message = can.Message(arbitration_id=self.tx_cob_id, data=msg_data, is_extended_id=False)
        self.bus.send(message)
        
        # Wait for response
        return self.wait_for_response()
    
    def send_sdo_read(self, index, subindex):
        """
        Send SDO read command
        
        Args:
            index: Object index (16-bit)
            subindex: Object subindex (8-bit)
        """
        msg_data = [0x40, index & 0xFF, (index >> 8) & 0xFF, subindex, 0, 0, 0, 0]
        
        message = can.Message(arbitration_id=self.tx_cob_id, data=msg_data, is_extended_id=False)
        self.bus.send(message)
        
        return self.wait_for_response()
    
    def wait_for_response(self, timeout=1.0):
        """
        Wait for SDO response
        
        Args:
            timeout: Timeout in seconds
            
        Returns:
            Response message or None if timeout
        """
        start_time = time.time()
        while time.time() - start_time < timeout:
            message = self.bus.recv(timeout=0.1)
            if message and message.arbitration_id == self.rx_cob_id:
                return message
        return None
    
    def set_can_id(self, can_id):
        """Set CAN ID (needed when SW3 is all OFF)"""
        response = self.send_sdo_write(0x6510, 0x0F, can_id, 1)
        return response is not None
    
    def set_operation_mode(self, mode):
        """
        Set operation mode
        Args:
            mode: 3 = Speed mode with Acc/Dec
        """
        response = self.send_sdo_write(0x6060, 0x00, mode, 1)
        return response is not None
    
    def set_control_word(self, control_word):
        """
        Set control word
        Args:
            control_word: 0x06=Disable, 0x0F=Enable, 0x86=Clear alarm
        """
        response = self.send_sdo_write(0x6040, 0x00, control_word, 2)
        return response is not None
    
    def set_target_velocity_rpm(self, rpm):
        """
        Set target velocity in RPM
        Args:
            rpm: Target speed in RPM (signed 16-bit)
        """
        # Convert to signed 16-bit value
        if rpm < 0:
            rpm_value = (1 << 16) + rpm  # Two's complement for negative values
        else:
            rpm_value = rpm
        response = self.send_sdo_write(0x2FF0, 0x09, rpm_value, 2)
        return response is not None
    
    def get_status_word(self):
        """Get driver status word"""
        response = self.send_sdo_read(0x6041, 0x00)
        if response and len(response.data) >= 8:
            status = response.data[4] | (response.data[5] << 8)
            return status
        return None
    
    def initialize_motor(self):
        """Initialize motor for operation"""
        # Step 1: Set CAN ID (since SW3 is all OFF)
        if not self.set_can_id(self.node_id):
            return False
        
        time.sleep(0.1)
        
        # Step 2: Set operation mode to speed mode with acceleration/deceleration
        if not self.set_operation_mode(3):
            return False
        
        time.sleep(0.1)
        
        # Step 3: Clear any alarms
        if not self.set_control_word(0x86):
            return False
        
        time.sleep(0.1)
        
        return True
    
    def enable_motor(self):
        """Enable motor for operation"""
        return self.set_control_word(0x0F)
    
    def disable_motor(self):
        """Disable motor"""
        return self.set_control_word(0x06)
    
    def stop_motor(self):
        """Stop motor by setting velocity to 0"""
        return self.set_target_velocity_rpm(0)
    
    @classmethod
    def close_bus(cls):
        """Close the shared CAN bus connection"""
        if hasattr(cls, '_bus_instance'):
            cls._bus_instance.shutdown()
            delattr(cls, '_bus_instance')


class KeyboardController:
    def __init__(self):
        self.old_settings = None
        
    def __enter__(self):
        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setraw(sys.stdin.fileno())
        return self
        
    def __exit__(self, type, value, traceback):
        if self.old_settings:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
    
    def get_key(self):
        """Get a single keypress"""
        if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
            ch = sys.stdin.read(1)
            
            # Handle arrow keys (escape sequences)
            if ch == '\x1b':  # ESC sequence
                ch += sys.stdin.read(2)
                if ch == '\x1b[A':
                    return 'UP'
                elif ch == '\x1b[B':
                    return 'DOWN'
                elif ch == '\x1b[C':
                    return 'RIGHT'
                elif ch == '\x1b[D':
                    return 'LEFT'
            
            return ch
        return None


class RobotController:
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """
        Initialize robot controller
        
        Args:
            interface: CAN interface type (default: 'socketcan')
            channel: CAN channel (default: 'can0')
            motor1_id: First motor node ID (default: 1)
        """
        self.motor1_id = motor1_id
        self.motor2_id = motor1_id + 1
        
        # Create motor controllers
        self.motor1 = L2DBMotorController(interface, channel, self.motor1_id)
        self.motor2 = L2DBMotorController(interface, channel, self.motor2_id)
        
        # Control parameters
        self.current_speed = 30  # Default speed in RPM
        self.max_speed = 100
        self.min_speed = 10
        self.speed_increment = 10
        
        # Robot state
        self.motors_initialized = False
        self.motors_enabled = False
        self.running = True
        
        print(f"Robot controller initialized - Motor 1 ID: {self.motor1_id}, Motor 2 ID: {self.motor2_id}")
        print(f"Default speed: {self.current_speed} RPM")
    
    def initialize_motors(self):
        """Initialize both motors"""
        print("Initializing motors...")
        
        motor1_ok = self.motor1.initialize_motor()
        time.sleep(0.2)
        motor2_ok = self.motor2.initialize_motor()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors initialized successfully")
            self.motors_initialized = True
            return True
        else:
            print(f"✗ Motor initialization failed - Motor 1: {'OK' if motor1_ok else 'FAIL'}, Motor 2: {'OK' if motor2_ok else 'FAIL'}")
            return False
    
    def enable_motors(self):
        """Enable both motors"""
        if not self.motors_initialized:
            print("Please initialize motors first (press 'i')")
            return False
            
        print("Enabling motors...")
        
        motor1_ok = self.motor1.enable_motor()
        time.sleep(0.1)
        motor2_ok = self.motor2.enable_motor()
        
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
        
        motor1_ok = self.motor1.disable_motor()
        time.sleep(0.1)
        motor2_ok = self.motor2.disable_motor()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors disabled")
            self.motors_enabled = False
            return True
        else:
            print("✗ Failed to disable motors")
            return False
    
    def stop_robot(self):
        """Stop both motors"""
        if not self.motors_enabled:
            return True
            
        motor1_ok = self.motor1.stop_motor()
        time.sleep(0.1)
        motor2_ok = self.motor2.stop_motor()
        
        return motor1_ok and motor2_ok
    
    def move_forward(self):
        """Move robot forward"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'e' to enable.")
            return False
        
        print(f"Moving forward at {self.current_speed} RPM")
        # Forward: motor1 = -rpm, motor2 = +rpm
        motor1_ok = self.motor1.set_target_velocity_rpm(-self.current_speed)
        time.sleep(0.05)
        motor2_ok = self.motor2.set_target_velocity_rpm(self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def move_backward(self):
        """Move robot backward"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'e' to enable.")
            return False
        
        print(f"Moving backward at {self.current_speed} RPM")
        # Backward: motor1 = +rpm, motor2 = -rpm
        motor1_ok = self.motor1.set_target_velocity_rpm(self.current_speed)
        time.sleep(0.05)
        motor2_ok = self.motor2.set_target_velocity_rpm(-self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def turn_left(self):
        """Turn robot left"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'e' to enable.")
            return False
        
        print(f"Turning left at {self.current_speed} RPM")
        # Left turn: both motors forward, motor1 slower
        turn_speed = self.current_speed // 2
        motor1_ok = self.motor1.set_target_velocity_rpm(-turn_speed)
        time.sleep(0.05)
        motor2_ok = self.motor2.set_target_velocity_rpm(self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def turn_right(self):
        """Turn robot right"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'e' to enable.")
            return False
        
        print(f"Turning right at {self.current_speed} RPM")
        # Right turn: both motors forward, motor2 slower
        turn_speed = self.current_speed // 2
        motor1_ok = self.motor1.set_target_velocity_rpm(-self.current_speed)
        time.sleep(0.05)
        motor2_ok = self.motor2.set_target_velocity_rpm(turn_speed)
        
        return motor1_ok and motor2_ok
    
    def spin_left(self):
        """Spin robot left in place"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'e' to enable.")
            return False
        
        print(f"Spinning left at {self.current_speed} RPM")
        # Spin left: motor1 backward, motor2 forward
        motor1_ok = self.motor1.set_target_velocity_rpm(self.current_speed)
        time.sleep(0.05)
        motor2_ok = self.motor2.set_target_velocity_rpm(self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def spin_right(self):
        """Spin robot right in place"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'e' to enable.")
            return False
        
        print(f"Spinning right at {self.current_speed} RPM")
        # Spin right: motor1 forward, motor2 backward
        motor1_ok = self.motor1.set_target_velocity_rpm(-self.current_speed)
        time.sleep(0.05)
        motor2_ok = self.motor2.set_target_velocity_rpm(-self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def increase_speed(self):
        """Increase current speed"""
        if self.current_speed < self.max_speed:
            self.current_speed += self.speed_increment
            print(f"Speed increased to {self.current_speed} RPM")
        else:
            print(f"Maximum speed reached ({self.max_speed} RPM)")
    
    def decrease_speed(self):
        """Decrease current speed"""
        if self.current_speed > self.min_speed:
            self.current_speed -= self.speed_increment
            print(f"Speed decreased to {self.current_speed} RPM")
        else:
            print(f"Minimum speed reached ({self.min_speed} RPM)")
    
    def get_status(self):
        """Get and display status of both motors"""
        print("Reading motor status...")
        
        status1 = self.motor1.get_status_word()
        time.sleep(0.1)
        status2 = self.motor2.get_status_word()
        
        print(f"Motor 1 Status: {hex(status1) if status1 else 'N/A'}")
        print(f"Motor 2 Status: {hex(status2) if status2 else 'N/A'}")
        
        if status1 and (status1 & 0x0008):
            print("⚠️  Motor 1 error detected!")
        if status2 and (status2 & 0x0008):
            print("⚠️  Motor 2 error detected!")
        
        return status1, status2
    
    def print_help(self):
        """Print help message"""
        print("\n" + "="*50)
        print("ROBOT KEYBOARD CONTROL")
        print("="*50)
        print("Movement Controls:")
        print("  ↑ / W     - Move Forward")
        print("  ↓ / S     - Move Backward")  
        print("  ← / A     - Turn Left")
        print("  → / D     - Turn Right")
        print("  Q / Z     - Spin Left")
        print("  E / C     - Spin Right")
        print("  Space     - Stop Robot")
        print("\nSpeed Controls:")
        print("  +         - Increase Speed")
        print("  -         - Decrease Speed")
        print("\nMotor Controls:")
        print("  I         - Initialize Motors")
        print("  O         - Enable Motors")
        print("  P         - Disable Motors")
        print("  T         - Get Status")
        print("\nOther:")
        print("  H         - Show this help")
        print("  X         - Exit Program")
        print("="*50)
        print(f"Current Speed: {self.current_speed} RPM")
        print(f"Motors Initialized: {'Yes' if self.motors_initialized else 'No'}")
        print(f"Motors Enabled: {'Yes' if self.motors_enabled else 'No'}")
        print("="*50)
    
    def run(self):
        """Main control loop"""
        print("Robot Keyboard Control Started")
        print("Press 'h' for help, 'x' to exit")
        
        with KeyboardController() as kb:
            while self.running:
                key = kb.get_key()
                
                if key:
                    # Convert to uppercase for consistency
                    key = key.upper() if len(key) == 1 else key
                    
                    # Movement commands
                    if key in ['UP', 'W']:
                        self.move_forward()
                    elif key in ['DOWN', 'S']:
                        self.move_backward()
                    elif key in ['LEFT', 'A']:
                        self.turn_left()
                    elif key in ['RIGHT', 'D']:
                        self.turn_right()
                    elif key in ['Q', 'Z']:
                        self.spin_left()
                    elif key in ['E', 'C']:
                        self.spin_right()
                    elif key == ' ':  # Space bar
                        print("Stopping robot")
                        self.stop_robot()
                    
                    # Speed control
                    elif key in ['+', '=']:
                        self.increase_speed()
                    elif key in ['-', '_']:
                        self.decrease_speed()
                    
                    # Motor control
                    elif key == 'I':
                        self.initialize_motors()
                    elif key == 'O':
                        self.enable_motors()
                    elif key == 'P':
                        self.disable_motors()
                    elif key == 'T':
                        self.get_status()
                    
                    # Other commands
                    elif key == 'H':
                        self.print_help()
                    elif key == 'X':
                        print("Exiting...")
                        self.running = False
                        break
                    
                    # Unknown key
                    elif key and key not in ['\n', '\r']:
                        print(f"Unknown command: {repr(key)}. Press 'h' for help.")
                
                time.sleep(0.05)  # Small delay to prevent excessive CPU usage
        
        # Cleanup
        print("Stopping and disabling motors...")
        self.stop_robot()
        time.sleep(0.5)
        self.disable_motors()
    
    def close(self):
        """Close CAN bus connection"""
        L2DBMotorController.close_bus()


def main():
    # Configuration
    CAN_INTERFACE = 'socketcan'  # Use 'socketcan' for Linux
    CAN_CHANNEL = 'can0'         # CAN interface name
    MOTOR1_ID = 1                # First motor node ID (second motor will be ID+1)
    
    try:
        # Create robot controller
        robot = RobotController(
            interface=CAN_INTERFACE,
            channel=CAN_CHANNEL,
            motor1_id=MOTOR1_ID
        )
        
        # Show initial help
        robot.print_help()
        
        # Run main control loop
        robot.run()
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"Error: {e}")
    finally:
        try:
            robot.close()
        except:
            pass
        print("Robot controller closed")

if __name__ == "__main__":
    main()