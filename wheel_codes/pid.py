#!/usr/bin/env python3
"""
L2DB Series Dual Motor Control via CAN Bus with PID Tuning and Smooth Movement
Controls two motors via CANopen SDO protocol for robot movement
Motor 2 ID = Motor 1 ID + 1

Keyboard Controls:
- Arrow Keys: Move robot (Forward/Backward/Left/Right)
- W/A/S/D: Alternative movement keys
- Space: Stop robot
- +/-: Increase/Decrease speed
- 1-9: Set PID tuning mode
- P: PID Parameter adjustment mode
- R: Reset PID to defaults
- M: Toggle smooth movement mode
- Q: Quit program
"""

import can
import time
import struct
import sys
import select
import termios
import tty
import threading
import math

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
        """Send SDO write command"""
        cmd_map = {1: 0x2F, 2: 0x2B, 4: 0x23}
        cmd = cmd_map.get(data_size, 0x23)
        
        msg_data = [0] * 8
        msg_data[0] = cmd
        msg_data[1] = index & 0xFF
        msg_data[2] = (index >> 8) & 0xFF
        msg_data[3] = subindex
        
        for i in range(data_size):
            msg_data[4 + i] = (data >> (i * 8)) & 0xFF
        
        message = can.Message(arbitration_id=self.tx_cob_id, data=msg_data, is_extended_id=False)
        self.bus.send(message)
        
        return self.wait_for_response()
    
    def send_sdo_read(self, index, subindex):
        """Send SDO read command"""
        msg_data = [0x40, index & 0xFF, (index >> 8) & 0xFF, subindex, 0, 0, 0, 0]
        
        message = can.Message(arbitration_id=self.tx_cob_id, data=msg_data, is_extended_id=False)
        self.bus.send(message)
        
        return self.wait_for_response()
    
    def wait_for_response(self, timeout=1.0):
        """Wait for SDO response"""
        start_time = time.time()
        while time.time() - start_time < timeout:
            message = self.bus.recv(timeout=0.1)
            if message and message.arbitration_id == self.rx_cob_id:
                return message
        return None
    
    def set_can_id(self, can_id):
        """Set CAN ID"""
        response = self.send_sdo_write(0x6510, 0x0F, can_id, 1)
        return response is not None
    
    def set_operation_mode(self, mode):
        """Set operation mode (3 = Speed mode with Acc/Dec)"""
        response = self.send_sdo_write(0x6060, 0x00, mode, 1)
        return response is not None
    
    def set_control_word(self, control_word):
        """Set control word"""
        response = self.send_sdo_write(0x6040, 0x00, control_word, 2)
        return response is not None
    
    def set_target_velocity_rpm(self, rpm):
        """Set target velocity in RPM"""
        if rpm < 0:
            rpm_value = (1 << 16) + rpm
        else:
            rpm_value = rpm
        response = self.send_sdo_write(0x2FF0, 0x09, rpm_value, 2)
        return response is not None
    
    def set_acceleration(self, acc_rpm_per_sec):
        """Set acceleration in RPM/sec"""
        response = self.send_sdo_write(0x6083, 0x00, acc_rpm_per_sec, 4)
        return response is not None
    
    def set_deceleration(self, dec_rpm_per_sec):
        """Set deceleration in RPM/sec"""
        response = self.send_sdo_write(0x6084, 0x00, dec_rpm_per_sec, 4)
        return response is not None
    
    def set_pid_kp(self, kp):
        """Set PID Proportional gain"""
        response = self.send_sdo_write(0x2FF0, 0x01, int(kp * 100), 2)  # Scale for integer
        return response is not None
    
    def set_pid_ki(self, ki):
        """Set PID Integral gain"""
        response = self.send_sdo_write(0x2FF0, 0x02, int(ki * 100), 2)
        return response is not None
    
    def set_pid_kd(self, kd):
        """Set PID Derivative gain"""
        response = self.send_sdo_write(0x2FF0, 0x03, int(kd * 100), 2)
        return response is not None
    
    def get_actual_velocity(self):
        """Get actual velocity"""
        response = self.send_sdo_read(0x606C, 0x00)
        if response and len(response.data) >= 8:
            velocity = struct.unpack('<i', bytes(response.data[4:8]))[0]
            return velocity
        return None
    
    def get_status_word(self):
        """Get driver status word"""
        response = self.send_sdo_read(0x6041, 0x00)
        if response and len(response.data) >= 8:
            status = response.data[4] | (response.data[5] << 8)
            return status
        return None
    
    def initialize_motor(self):
        """Initialize motor for operation"""
        if not self.set_can_id(self.node_id):
            return False
        time.sleep(0.1)
        
        if not self.set_operation_mode(3):
            return False
        time.sleep(0.1)
        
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


class PIDTuner:
    def __init__(self):
        self.kp = 1.0
        self.ki = 0.1
        self.kd = 0.01
        self.acceleration = 100  # RPM/sec
        self.deceleration = 100  # RPM/sec
        
        # Default presets
        self.presets = {
            1: {"name": "Aggressive", "kp": 2.0, "ki": 0.5, "kd": 0.1, "acc": 200, "dec": 200},
            2: {"name": "Balanced", "kp": 1.0, "ki": 0.1, "kd": 0.01, "acc": 100, "dec": 100},
            3: {"name": "Smooth", "kp": 0.5, "ki": 0.05, "kd": 0.005, "acc": 50, "dec": 50},
            4: {"name": "Precise", "kp": 1.5, "ki": 0.2, "kd": 0.05, "acc": 75, "dec": 75},
            5: {"name": "Slow", "kp": 0.3, "ki": 0.02, "kd": 0.001, "acc": 25, "dec": 25},
            6: {"name": "Fast", "kp": 3.0, "ki": 0.8, "kd": 0.2, "acc": 300, "dec": 300},
            7: {"name": "Custom1", "kp": 1.2, "ki": 0.15, "kd": 0.02, "acc": 120, "dec": 120},
            8: {"name": "Custom2", "kp": 0.8, "ki": 0.08, "kd": 0.008, "acc": 80, "dec": 80},
            9: {"name": "Test", "kp": 1.0, "ki": 0.0, "kd": 0.0, "acc": 50, "dec": 50}
        }
    
    def load_preset(self, preset_num):
        """Load a PID preset"""
        if preset_num in self.presets:
            preset = self.presets[preset_num]
            self.kp = preset["kp"]
            self.ki = preset["ki"]
            self.kd = preset["kd"]
            self.acceleration = preset["acc"]
            self.deceleration = preset["dec"]
            return preset["name"]
        return None
    
    def get_current_params(self):
        """Get current PID parameters"""
        return {
            "kp": self.kp,
            "ki": self.ki,
            "kd": self.kd,
            "acc": self.acceleration,
            "dec": self.deceleration
        }
    
    def adjust_parameter(self, param, increment):
        """Adjust a specific parameter"""
        if param == "kp":
            self.kp = max(0.0, self.kp + increment)
        elif param == "ki":
            self.ki = max(0.0, self.ki + increment)
        elif param == "kd":
            self.kd = max(0.0, self.kd + increment)
        elif param == "acc":
            self.acceleration = max(10, self.acceleration + int(increment * 10))
        elif param == "dec":
            self.deceleration = max(10, self.deceleration + int(increment * 10))


class SmoothMovement:
    def __init__(self):
        self.enabled = True
        self.ramp_time = 0.5  # Seconds to reach target speed
        self.update_rate = 0.05  # Update every 50ms
        self.current_motor1_speed = 0
        self.current_motor2_speed = 0
        self.target_motor1_speed = 0
        self.target_motor2_speed = 0
        self.movement_thread = None
        self.running = False
    
    def set_target(self, motor1_rpm, motor2_rpm):
        """Set target speeds for smooth movement"""
        self.target_motor1_speed = motor1_rpm
        self.target_motor2_speed = motor2_rpm
    
    def start_smooth_movement(self, robot_controller):
        """Start smooth movement thread"""
        if self.movement_thread and self.movement_thread.is_alive():
            return
        
        self.running = True
        self.movement_thread = threading.Thread(
            target=self._smooth_movement_loop, 
            args=(robot_controller,)
        )
        self.movement_thread.daemon = True
        self.movement_thread.start()
    
    def stop_smooth_movement(self):
        """Stop smooth movement thread"""
        self.running = False
        if self.movement_thread:
            self.movement_thread.join(timeout=1.0)
    
    def _smooth_movement_loop(self, robot_controller):
        """Smooth movement control loop"""
        while self.running:
            # Calculate speed difference
            motor1_diff = self.target_motor1_speed - self.current_motor1_speed
            motor2_diff = self.target_motor2_speed - self.current_motor2_speed
            
            # Calculate increment based on ramp time
            increment = self.update_rate / self.ramp_time
            
            # Apply increment
            if abs(motor1_diff) > 1:
                self.current_motor1_speed += motor1_diff * increment
            else:
                self.current_motor1_speed = self.target_motor1_speed
            
            if abs(motor2_diff) > 1:
                self.current_motor2_speed += motor2_diff * increment
            else:
                self.current_motor2_speed = self.target_motor2_speed
            
            # Send speeds to motors
            if robot_controller.motors_enabled:
                robot_controller.motor1.set_target_velocity_rpm(int(self.current_motor1_speed))
                robot_controller.motor2.set_target_velocity_rpm(int(self.current_motor2_speed))
            
            time.sleep(self.update_rate)


class RobotController:
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """Initialize robot controller"""
        self.motor1_id = motor1_id
        self.motor2_id = motor1_id + 1
        
        # Create motor controllers
        self.motor1 = L2DBMotorController(interface, channel, self.motor1_id)
        self.motor2 = L2DBMotorController(interface, channel, self.motor2_id)
        
        # Control parameters
        self.current_speed = 30
        self.max_speed = 100
        self.min_speed = 10
        self.speed_increment = 10
        
        # Robot state
        self.motors_initialized = False
        self.motors_enabled = False
        self.running = True
        
        # PID and smooth movement
        self.pid_tuner = PIDTuner()
        self.smooth_movement = SmoothMovement()
        self.tuning_mode = None
        self.pid_adjust_mode = None
        
        print(f"Robot controller initialized - Motor 1 ID: {self.motor1_id}, Motor 2 ID: {self.motor2_id}")
    
    def apply_pid_settings(self):
        """Apply current PID settings to both motors"""
        if not self.motors_initialized:
            return False
        
        params = self.pid_tuner.get_current_params()
        
        # Apply to Motor 1
        self.motor1.set_pid_kp(params["kp"])
        time.sleep(0.05)
        self.motor1.set_pid_ki(params["ki"])
        time.sleep(0.05)
        self.motor1.set_pid_kd(params["kd"])
        time.sleep(0.05)
        self.motor1.set_acceleration(params["acc"])
        time.sleep(0.05)
        self.motor1.set_deceleration(params["dec"])
        time.sleep(0.05)
        
        # Apply to Motor 2
        self.motor2.set_pid_kp(params["kp"])
        time.sleep(0.05)
        self.motor2.set_pid_ki(params["ki"])
        time.sleep(0.05)
        self.motor2.set_pid_kd(params["kd"])
        time.sleep(0.05)
        self.motor2.set_acceleration(params["acc"])
        time.sleep(0.05)
        self.motor2.set_deceleration(params["dec"])
        
        return True
    
    def initialize_motors(self):
        """Initialize both motors"""
        print("Initializing motors...")
        
        motor1_ok = self.motor1.initialize_motor()
        time.sleep(0.2)
        motor2_ok = self.motor2.initialize_motor()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors initialized successfully")
            self.motors_initialized = True
            
            # Apply default PID settings
            if self.apply_pid_settings():
                print("✓ PID settings applied")
            
            return True
        else:
            print(f"✗ Motor initialization failed")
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
            
            # Start smooth movement if enabled
            if self.smooth_movement.enabled:
                self.smooth_movement.start_smooth_movement(self)
            
            return True
        else:
            print("✗ Failed to enable motors")
            return False
    
    def disable_motors(self):
        """Disable both motors"""
        print("Disabling motors...")
        
        # Stop smooth movement
        self.smooth_movement.stop_smooth_movement()
        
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
    
    def set_motor_speeds(self, motor1_rpm, motor2_rpm):
        """Set motor speeds (with or without smooth movement)"""
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        if self.smooth_movement.enabled:
            self.smooth_movement.set_target(motor1_rpm, motor2_rpm)
        else:
            self.motor1.set_target_velocity_rpm(motor1_rpm)
            time.sleep(0.05)
            self.motor2.set_target_velocity_rpm(motor2_rpm)
        
        return True
    
    def move_forward(self):
        """Move robot forward"""
        print(f"Moving forward at {self.current_speed} RPM")
        return self.set_motor_speeds(-self.current_speed, self.current_speed)
    
    def move_backward(self):
        """Move robot backward"""
        print(f"Moving backward at {self.current_speed} RPM")
        return self.set_motor_speeds(self.current_speed, -self.current_speed)
    
    def turn_left(self):
        """Turn robot left"""
        print(f"Turning left at {self.current_speed} RPM")
        turn_speed = self.current_speed // 2
        return self.set_motor_speeds(-turn_speed, self.current_speed)
    
    def turn_right(self):
        """Turn robot right"""
        print(f"Turning right at {self.current_speed} RPM")
        turn_speed = self.current_speed // 2
        return self.set_motor_speeds(-self.current_speed, turn_speed)
    
    def spin_left(self):
        """Spin robot left in place"""
        print(f"Spinning left at {self.current_speed} RPM")
        return self.set_motor_speeds(self.current_speed, self.current_speed)
    
    def spin_right(self):
        """Spin robot right in place"""
        print(f"Spinning right at {self.current_speed} RPM")
        return self.set_motor_speeds(-self.current_speed, -self.current_speed)
    
    def stop_robot(self):
        """Stop both motors"""
        return self.set_motor_speeds(0, 0)
    
    def load_pid_preset(self, preset_num):
        """Load PID preset"""
        preset_name = self.pid_tuner.load_preset(preset_num)
        if preset_name:
            print(f"Loaded PID preset {preset_num}: {preset_name}")
            params = self.pid_tuner.get_current_params()
            print(f"Kp={params['kp']:.2f}, Ki={params['ki']:.3f}, Kd={params['kd']:.3f}")
            print(f"Acc={params['acc']}, Dec={params['dec']}")
            
            if self.motors_initialized:
                self.apply_pid_settings()
                print("✓ Settings applied to motors")
            return True
        return False
    
    def toggle_smooth_movement(self):
        """Toggle smooth movement mode"""
        self.smooth_movement.enabled = not self.smooth_movement.enabled
        print(f"Smooth movement: {'ENABLED' if self.smooth_movement.enabled else 'DISABLED'}")
        
        if self.smooth_movement.enabled and self.motors_enabled:
            self.smooth_movement.start_smooth_movement(self)
        elif not self.smooth_movement.enabled:
            self.smooth_movement.stop_smooth_movement()
    
    def enter_pid_adjust_mode(self):
        """Enter PID parameter adjustment mode"""
        self.pid_adjust_mode = "kp"
        print("\n=== PID ADJUSTMENT MODE ===")
        print("Adjusting: Kp (Proportional)")
        print("Controls: +/- to adjust, N/P to switch parameter, ESC to exit")
        self.show_current_pid()
    
    def handle_pid_adjustment(self, key):
        """Handle PID adjustment keys"""
        if key == '\x1b':  # ESC
            self.pid_adjust_mode = None
            print("Exited PID adjustment mode")
            return
        
        increment = 0.1 if self.pid_adjust_mode in ["kp", "ki", "kd"] else 10
        
        if key in ['+', '=']:
            self.pid_tuner.adjust_parameter(self.pid_adjust_mode, increment)
            if self.motors_initialized:
                self.apply_pid_settings()
        elif key in ['-', '_']:
            self.pid_tuner.adjust_parameter(self.pid_adjust_mode, -increment)
            if self.motors_initialized:
                self.apply_pid_settings()
        elif key.upper() == 'N':  # Next parameter
            params = ["kp", "ki", "kd", "acc", "dec"]
            current_idx = params.index(self.pid_adjust_mode)
            self.pid_adjust_mode = params[(current_idx + 1) % len(params)]
            param_names = {"kp": "Proportional", "ki": "Integral", "kd": "Derivative", 
                          "acc": "Acceleration", "dec": "Deceleration"}
            print(f"Now adjusting: {param_names[self.pid_adjust_mode]}")
        elif key.upper() == 'P':  # Previous parameter
            params = ["kp", "ki", "kd", "acc", "dec"]
            current_idx = params.index(self.pid_adjust_mode)
            self.pid_adjust_mode = params[(current_idx - 1) % len(params)]
            param_names = {"kp": "Proportional", "ki": "Integral", "kd": "Derivative", 
                          "acc": "Acceleration", "dec": "Deceleration"}
            print(f"Now adjusting: {param_names[self.pid_adjust_mode]}")
        
        self.show_current_pid()
    
    def show_current_pid(self):
        """Show current PID parameters"""
        params = self.pid_tuner.get_current_params()
        print(f"Current PID: Kp={params['kp']:.2f}, Ki={params['ki']:.3f}, Kd={params['kd']:.3f}")
        print(f"Acc/Dec: {params['acc']}/{params['dec']} RPM/s")
        if self.pid_adjust_mode:
            print(f"Adjusting: {self.pid_adjust_mode.upper()} = {params[self.pid_adjust_mode]}")
    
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
        
        # Get actual velocities
        vel1 = self.motor1.get_actual_velocity()
        time.sleep(0.1)
        vel2 = self.motor2.get_actual_velocity()
        
        print(f"Motor 1: Status={hex(status1) if status1 else 'N/A'}, Velocity={vel1 if vel1 else 'N/A'} RPM")
        print(f"Motor 2: Status={hex(status2) if status2 else 'N/A'}, Velocity={vel2 if vel2 else 'N/A'} RPM")
        
        if status1 and (status1 & 0x0008):
            print("⚠️  Motor 1 error detected!")
        if status2 and (status2 & 0x0008):
            print("⚠️  Motor 2 error detected!")
        
        return status1, status2
    
    def print_help(self):
        """Print help message"""
        print("\n" + "="*60)
        print("ROBOT KEYBOARD CONTROL WITH PID TUNING")
        print("="*60)
        print("Movement Controls:")
        print("  ↑ / W         - Move Forward")
        print("  ↓ / S         - Move Backward")  
        print("  ← / A         - Turn Left")
        print("  → / D         - Turn Right")
        print("  Q / Z         - Spin Left")
        print("  E / C         - Spin Right")
        print("  Space         - Stop Robot")
        print("\nSpeed Controls:")
        print("  + / =         - Increase Speed")
        print("  - / _         - Decrease Speed")
        print("\nMotor Controls:")
        print("  I             - Initialize Motors")
        print("  O             - Enable Motors")
        print("  L             - Disable Motors")
        print("  T             - Get Status")
        print("\nPID Tuning:")
        print("  1-9           - Load PID Preset (1=Aggressive, 2=Balanced, 3=Smooth)")
        print("  P             - Enter PID Adjustment Mode")
        print("  R             - Reset to Default PID")
        print("  M             - Toggle Smooth Movement")
        print("\nOther:")
        print("  H             - Show this help")
        print("  X             - Exit Program")
        print("="*60)
        print(f"Current Speed: {self.current_speed} RPM")
        print(f"Motors Initialized: {'Yes' if self.motors_initialized else 'No'}")
        print(f"Motors Enabled: {'Yes' if self.motors_enabled else 'No'}")
        print(f"Smooth Movement: {'ENABLED' if self.smooth_movement.enabled else 'DISABLED'}")
        params = self.pid_tuner.get_current_params()
        print(f"PID: Kp={params['kp']:.2f}, Ki={params['ki']:.3f}, Kd={params['kd']:.3f}")
        print("="*60)
    
    def run(self):
        """Main control loop"""
        print("Robot Keyboard Control with PID Tuning Started")
        print("Press 'h' for help, 'x' to exit")
        
        with KeyboardController() as kb:
            while self.running:
                key = kb.get_key()
                
                if key:
                    # Handle PID adjustment mode
                    if self.pid_adjust_mode:
                        self.handle_pid_adjustment(key)
                        continue
                    
                    # Convert to uppercase for consistency
                    key = key.upper() if len(key) == 1 else key
                    
                    # Movement commands
                    if key in ['UP', 'W']:
                        self.move_forward()
                    elif key in ['DOWN', 'S']:self.move_backward()
                    elif key in ['LEFT', 'A']:
                        self.turn_left()
                    elif key in ['RIGHT', 'D']:
                        self.turn_right()
                    elif key in ['Q', 'Z']:
                        self.spin_left()
                    elif key in ['E', 'C']:
                        self.spin_right()
                    elif key == ' ':  # Space
                        print("Stopping robot")
                        self.stop_robot()
                    
                    # Speed controls
                    elif key in ['+', '=']:
                        self.increase_speed()
                    elif key in ['-', '_']:
                        self.decrease_speed()
                    
                    # Motor controls
                    elif key == 'I':
                        self.initialize_motors()
                    elif key == 'O':
                        self.enable_motors()
                    elif key == 'L':
                        self.disable_motors()
                    elif key == 'T':
                        self.get_status()
                    
                    # PID tuning controls
                    elif key in ['1', '2', '3', '4', '5', '6', '7', '8', '9']:
                        preset_num = int(key)
                        self.load_pid_preset(preset_num)
                    elif key == 'P':
                        self.enter_pid_adjust_mode()
                    elif key == 'R':
                        print("Resetting PID to defaults...")
                        self.load_pid_preset(2)  # Load balanced preset as default
                    elif key == 'M':
                        self.toggle_smooth_movement()
                    
                    # Help and exit
                    elif key == 'H':
                        self.print_help()
                    elif key == 'X':
                        print("Exiting...")
                        self.running = False
                        break
                    
                    # Unknown key
                    elif key and key != '\x03':  # Ignore Ctrl+C
                        pass  # Silently ignore unknown keys
                
                time.sleep(0.01)  # Small delay to prevent excessive CPU usage
        
        # Cleanup
        self.cleanup()
    
    def cleanup(self):
        """Cleanup resources"""
        print("Cleaning up...")
        
        # Stop smooth movement
        self.smooth_movement.stop_smooth_movement()
        
        # Stop and disable motors
        if self.motors_enabled:
            self.stop_robot()
            time.sleep(0.2)
            self.disable_motors()
        
        # Close CAN bus
        L2DBMotorController.close_bus()
        print("Cleanup complete")


def main():
    """Main function"""
    import argparse
    
    parser = argparse.ArgumentParser(description='L2DB Dual Motor Robot Controller')
    parser.add_argument('--interface', default='socketcan', help='CAN interface type')
    parser.add_argument('--channel', default='can0', help='CAN channel')
    parser.add_argument('--motor1-id', type=int, default=1, help='Motor 1 CAN ID')
    
    args = parser.parse_args()
    
    try:
        # Create and run robot controller
        robot = RobotController(
            interface=args.interface,
            channel=args.channel,
            motor1_id=args.motor1_id
        )
        
        robot.run()
        
    except KeyboardInterrupt:
        print("\nProgram interrupted by user")
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Ensure cleanup happens
        try:
            L2DBMotorController.close_bus()
        except:
            pass


if __name__ == "__main__":
    main()