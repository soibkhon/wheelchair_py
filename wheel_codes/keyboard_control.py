#!/usr/bin/env python3
"""
Robot Keyboard Controller - High Level Control Interface
Controls dual motor robot with keyboard commands
Uses L2DB Motor Driver for low-level CAN communication
Updated with PID control and real-time plotting
"""

import time
import sys
import select
import termios
import tty
import threading
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from datetime import datetime
from l2db_motor_driver import L2DBMotorDriver


class KeyboardController:
    """Context manager for raw keyboard input"""
    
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
        """
        Get a single keypress
        
        Returns:
            str: Key pressed or None if no key available
        """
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
    """High-level robot controller with keyboard interface and PID control"""
    
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """
        Initialize robot controller
        
        Args:
            interface: CAN interface type (default: 'socketcan')
            channel: CAN channel (default: 'can0')
            motor1_id: First motor node ID (second motor will be ID+1)
        """
        self.motor1_id = motor1_id
        self.motor2_id = motor1_id + 1
        
        # Create motor drivers
        self.motor1 = L2DBMotorDriver(interface, channel, self.motor1_id)
        self.motor2 = L2DBMotorDriver(interface, channel, self.motor2_id)
        
        # Control parameters
        self.current_speed = 10  # Default speed in RPM
        self.max_speed = 100
        self.min_speed = 10
        self.speed_increment = 10
        
        # PID control parameters
        self.pid_enabled = False
        self.kp = 0.5
        self.ki = 0.01
        self.kd = 0.2
        
        # Plotting parameters
        self.plot_enabled = False
        self.plot_thread = None
        self.plot_stop_event = threading.Event()
        self.fig = None
        self.axes = None
        
        # Robot state
        self.motors_initialized = False
        self.motors_enabled = False
        self.running = True
        
        print(f"Robot controller initialized")
        print(f"Motor 1 ID: {self.motor1_id}, Motor 2 ID: {self.motor2_id}")
        print(f"Default speed: {self.current_speed} RPM")
        print(f"PID Control: {'Enabled' if self.pid_enabled else 'Disabled'}")
        print(f"Real-time Plotting: {'Enabled' if self.plot_enabled else 'Disabled'}")
    
    def initialize_motors(self):
        """
        Initialize both motors
        
        Returns:
            bool: True if both motors initialized successfully
        """
        print("Initializing motors...")
        
        motor1_ok = self.motor1.initialize()
        time.sleep(0.2)
        motor2_ok = self.motor2.initialize()
        
        if motor1_ok and motor2_ok:
            print("✓ Motors initialized successfully")
            
            # Set PID gains
            self.motor1.set_pid_gains(kp=self.kp, ki=self.ki, kd=self.kd)
            time.sleep(0.1)
            self.motor2.set_pid_gains(kp=self.kp, ki=self.ki, kd=self.kd)
            
            self.motors_initialized = True
            return True
        else:
            print(f"✗ Motor initialization failed")
            print(f"  Motor 1: {'OK' if motor1_ok else 'FAIL'}")
            print(f"  Motor 2: {'OK' if motor2_ok else 'FAIL'}")
            return False
    
    def enable_motors(self):
        """
        Enable both motors
        
        Returns:
            bool: True if both motors enabled successfully
        """
        if not self.motors_initialized:
            print("Please initialize motors first (press 'i')")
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
        """
        Disable both motors
        
        Returns:
            bool: True if both motors disabled successfully
        """
        print("Disabling motors...")
        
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
    
    def stop_robot(self):
        """
        Stop both motors
        
        Returns:
            bool: True if both motors stopped successfully
        """
        if not self.motors_enabled:
            return True
            
        print("Stopping robot")
        motor1_ok = self.motor1.stop()
        time.sleep(0.05)
        motor2_ok = self.motor2.stop()
        
        return motor1_ok and motor2_ok
    
    def emergency_stop(self):
        """
        Emergency stop both motors
        
        Returns:
            bool: True if emergency stop successful
        """
        print("EMERGENCY STOP!")
        motor1_ok = self.motor1.emergency_stop()
        time.sleep(0.05)
        motor2_ok = self.motor2.emergency_stop()
        
        return motor1_ok and motor2_ok
    
    def release_emergency_stop(self):
        """
        Release emergency stop
        
        Returns:
            bool: True if successful
        """
        print("Releasing emergency stop")
        motor1_ok = self.motor1.release_emergency_stop()
        time.sleep(0.05)
        motor2_ok = self.motor2.release_emergency_stop()
        
        return motor1_ok and motor2_ok
    
    def move_forward(self):
        """
        Move robot forward
        
        Returns:
            bool: True if command sent successfully
        """
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        print(f"Moving forward at {self.current_speed} RPM")
        # Forward: motor1 = -rpm (left wheel), motor2 = +rpm (right wheel)
        if self.pid_enabled:
            motor1_ok = self.motor1.pid_control_step(-self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.pid_control_step(self.current_speed)
        else:
            motor1_ok = self.motor1.set_target_velocity_rpm(-self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.set_target_velocity_rpm(self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def move_backward(self):
        """
        Move robot backward
        
        Returns:
            bool: True if command sent successfully
        """
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        print(f"Moving backward at {self.current_speed} RPM")
        # Backward: motor1 = +rpm, motor2 = -rpm
        if self.pid_enabled:
            motor1_ok = self.motor1.pid_control_step(self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.pid_control_step(-self.current_speed)
        else:
            motor1_ok = self.motor1.set_target_velocity_rpm(self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.set_target_velocity_rpm(-self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def turn_left(self):
        """
        Turn robot left (gentle turn)
        
        Returns:
            bool: True if command sent successfully
        """
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        print(f"Turning left at {self.current_speed} RPM")
        # Left turn: left wheel slower, right wheel normal speed
        turn_speed = self.current_speed // 2
        if self.pid_enabled:
            motor1_ok = self.motor1.pid_control_step(-turn_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.pid_control_step(self.current_speed)
        else:
            motor1_ok = self.motor1.set_target_velocity_rpm(-turn_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.set_target_velocity_rpm(self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def turn_right(self):
        """
        Turn robot right (gentle turn)
        
        Returns:
            bool: True if command sent successfully
        """
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        print(f"Turning right at {self.current_speed} RPM")
        # Right turn: left wheel normal speed, right wheel slower
        turn_speed = self.current_speed // 2
        if self.pid_enabled:
            motor1_ok = self.motor1.pid_control_step(-self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.pid_control_step(turn_speed)
        else:
            motor1_ok = self.motor1.set_target_velocity_rpm(-self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.set_target_velocity_rpm(turn_speed)
        
        return motor1_ok and motor2_ok
    
    def spin_left(self):
        """
        Spin robot left in place
        
        Returns:
            bool: True if command sent successfully
        """
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        print(f"Spinning left at {self.current_speed} RPM")
        # Spin left: left wheel backward, right wheel forward
        if self.pid_enabled:
            motor1_ok = self.motor1.pid_control_step(self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.pid_control_step(self.current_speed)
        else:
            motor1_ok = self.motor1.set_target_velocity_rpm(self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.set_target_velocity_rpm(self.current_speed)
        
        return motor1_ok and motor2_ok
    
    def spin_right(self):
        """
        Spin robot right in place
        
        Returns:
            bool: True if command sent successfully
        """
        if not self.motors_enabled:
            print("Motors not enabled. Press 'o' to enable.")
            return False
        
        print(f"Spinning right at {self.current_speed} RPM")
        # Spin right: left wheel forward, right wheel backward
        if self.pid_enabled:
            motor1_ok = self.motor1.pid_control_step(-self.current_speed)
            time.sleep(0.05)
            motor2_ok = self.motor2.pid_control_step(-self.current_speed)
        else:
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
    
    def toggle_pid_control(self):
        """Toggle PID control on/off"""
        self.pid_enabled = not self.pid_enabled
        print(f"PID Control: {'Enabled' if self.pid_enabled else 'Disabled'}")
    
    def start_plotting(self):
        """Start real-time plotting in a separate thread"""
        if self.plot_enabled:
            print("Plotting already running")
            return
        
        self.plot_enabled = True
        self.plot_stop_event.clear()
        
        # Enable data logging on both motors
        self.motor1.enable_data_logging()
        self.motor2.enable_data_logging()
        
        # Start plotting thread
        self.plot_thread = threading.Thread(target=self._plot_worker, daemon=True)
        self.plot_thread.start()
        print("Real-time plotting started")
    
    def stop_plotting(self):
        """Stop real-time plotting"""
        if not self.plot_enabled:
            print("Plotting not running")
            return
        
        self.plot_enabled = False
        self.plot_stop_event.set()
        
        # Disable data logging
        self.motor1.disable_data_logging()
        self.motor2.disable_data_logging()
        
        if self.plot_thread and self.plot_thread.is_alive():
            self.plot_thread.join(timeout=2.0)
        
        if self.fig:
            plt.close(self.fig)
        
        print("Real-time plotting stopped")
    
    def _plot_worker(self):
        """Worker function for real-time plotting"""
        try:
            # Set up matplotlib for non-blocking mode
            plt.ion()
            
            # Create figure and subplots
            self.fig, self.axes = plt.subplots(2, 2, figsize=(15, 10))
            self.fig.suptitle('Real-time Motor PID Control Monitoring', fontsize=16)
            
            # Configure subplots
            ax1, ax2, ax3, ax4 = self.axes.flat
            
            # RPM tracking plot
            ax1.set_title('RPM Tracking')
            ax1.set_xlabel('Time (s)')
            ax1.set_ylabel('RPM')
            ax1.grid(True)
            ax1.legend(['Motor 1 Target', 'Motor 1 Actual', 'Motor 2 Target', 'Motor 2 Actual'])
            
            # Error plot
            ax2.set_title('Tracking Error')
            ax2.set_xlabel('Time (s)')
            ax2.set_ylabel('Error (RPM)')
            ax2.grid(True)
            ax2.legend(['Motor 1 Error', 'Motor 2 Error'])
            
            # PID Output plot
            ax3.set_title('PID Controller Output')
            ax3.set_xlabel('Time (s)')
            ax3.set_ylabel('PID Output')
            ax3.grid(True)
            ax3.legend(['Motor 1 Output', 'Motor 2 Output'])
            
            # Current plot
            ax4.set_title('Motor Current')
            ax4.set_xlabel('Time (s)')
            ax4.set_ylabel('Current (A)')
            ax4.grid(True)
            ax4.legend(['Motor 1 Current', 'Motor 2 Current'])
            
            plt.tight_layout()
            
            # Animation function
            def update_plots(frame):
                if self.plot_stop_event.is_set():
                    return
                
                # Get data from both motors
                data1 = self.motor1.get_plot_data()
                data2 = self.motor2.get_plot_data()
                
                if not data1['time'] or not data2['time']:
                    return
                
                # Convert absolute time to relative time
                if data1['time']:
                    start_time1 = data1['time'][0]
                    rel_time1 = [(t - start_time1) for t in data1['time']]
                else:
                    rel_time1 = []
                
                if data2['time']:
                    start_time2 = data2['time'][0]
                    rel_time2 = [(t - start_time2) for t in data2['time']]
                else:
                    rel_time2 = []
                
                # Clear all axes
                for ax in self.axes.flat:
                    ax.clear()
                
                # RPM tracking plot
                ax1.set_title('RPM Tracking')
                ax1.set_xlabel('Time (s)')
                ax1.set_ylabel('RPM')
                ax1.grid(True)
                
                if rel_time1 and data1['target_rpm'] and data1['actual_rpm']:
                    ax1.plot(rel_time1, data1['target_rpm'], 'r--', label='Motor 1 Target', linewidth=2)
                    ax1.plot(rel_time1, data1['actual_rpm'], 'r-', label='Motor 1 Actual', linewidth=2)
                
                if rel_time2 and data2['target_rpm'] and data2['actual_rpm']:
                    ax1.plot(rel_time2, data2['target_rpm'], 'b--', label='Motor 2 Target', linewidth=2)
                    ax1.plot(rel_time2, data2['actual_rpm'], 'b-', label='Motor 2 Actual', linewidth=2)
                
                ax1.legend()
                
                # Error plot
                ax2.set_title('Tracking Error')
                ax2.set_xlabel('Time (s)')
                ax2.set_ylabel('Error (RPM)')
                ax2.grid(True)
                
                if rel_time1 and data1['error']:
                    ax2.plot(rel_time1, data1['error'], 'r-', label='Motor 1 Error', linewidth=2)
                
                if rel_time2 and data2['error']:
                    ax2.plot(rel_time2, data2['error'], 'b-', label='Motor 2 Error', linewidth=2)
                
                ax2.axhline(y=0, color='k', linestyle='--', alpha=0.5)
                ax2.legend()
                
                # PID Output plot
                ax3.set_title('PID Controller Output')
                ax3.set_xlabel('Time (s)')
                ax3.set_ylabel('PID Output')
                ax3.grid(True)
                
                if rel_time1 and data1['pid_output']:
                    ax3.plot(rel_time1, data1['pid_output'], 'r-', label='Motor 1 Output', linewidth=2)
                
                if rel_time2 and data2['pid_output']:
                    ax3.plot(rel_time2, data2['pid_output'], 'b-', label='Motor 2 Output', linewidth=2)
                
                ax3.axhline(y=0, color='k', linestyle='--', alpha=0.5)
                ax3.legend()
                
                # Current plot
                ax4.set_title('Motor Current')
                ax4.set_xlabel('Time (s)')
                ax4.set_ylabel('Current (A)')
                ax4.grid(True)
                
                if rel_time1 and data1['current']:
                    ax4.plot(rel_time1, data1['current'], 'r-', label='Motor 1 Current', linewidth=2)
                
                if rel_time2 and data2['current']:
                    ax4.plot(rel_time2, data2['current'], 'b-', label='Motor 2 Current', linewidth=2)
                
                ax4.legend()
                
                plt.tight_layout()
            
            # Start animation
            ani = animation.FuncAnimation(self.fig, update_plots, interval=100, cache_frame_data=False)
            
            # Show plot
            plt.show()
            
            # Keep the plot alive until stop event
            while not self.plot_stop_event.is_set():
                plt.pause(0.1)
            
        except Exception as e:
            print(f"Plotting error: {e}")
        finally:
            if self.fig:
                plt.close(self.fig)
            plt.ioff()
    
    def clear_plot_data(self):
        """Clear all plot data from both motors"""
        self.motor1.clear_data_log()
        self.motor2.clear_data_log()
        print("Plot data cleared for both motors")
    def adjust_pid_gains(self, gain_type):
        """
        Adjust PID gains
        
        Args:
            gain_type: 'P', 'I', or 'D'
        """
        increment = 0.1
        
        if gain_type == 'P':
            self.kp += increment
            print(f"Kp increased to {self.kp:.2f}")
        elif gain_type == 'I':
            self.ki += increment
            print(f"Ki increased to {self.ki:.2f}")
        elif gain_type == 'D':
            self.kd += increment
            print(f"Kd increased to {self.kd:.2f}")
        
        # Update motor controllers if initialized
        if self.motors_initialized:
            self.motor1.set_pid_gains(kp=self.kp, ki=self.ki, kd=self.kd)
            self.motor2.set_pid_gains(kp=self.kp, ki=self.ki, kd=self.kd)
    
    def get_status(self):
        """Get and display comprehensive status of both motors"""
        print("Reading motor status...")
        
        status1 = self.motor1.get_comprehensive_status()
        time.sleep(0.1)
        status2 = self.motor2.get_comprehensive_status()
        
        print(f"Motor 1 (ID {self.motor1_id}):")
        print(f"  Status Word: {hex(status1['status_word']) if status1['status_word'] else 'N/A'}")
        print(f"  Actual RPM: {status1['actual_rpm'] if status1['actual_rpm'] else 'N/A'}")
        print(f"  High-res RPM: {status1['actual_rpm_high_res']:.3f}" if status1['actual_rpm_high_res'] else "  High-res RPM: N/A")
        print(f"  Position: {status1['actual_position'] if status1['actual_position'] else 'N/A'}")
        print(f"  Current: {status1['actual_current']:.2f}A" if status1['actual_current'] else "  Current: N/A")
        print(f"  DC Voltage: {status1['dc_voltage']}V" if status1['dc_voltage'] else "  DC Voltage: N/A")
        print(f"  Temperature: {status1['temperature']}°C" if status1['temperature'] else "  Temperature: N/A")
        print(f"  Error: {'Yes' if status1['has_error'] else 'No'}")
        if status1['error_code']:
            print(f"  Error Code: {hex(status1['error_code'])}")
        
        print(f"Motor 2 (ID {self.motor2_id}):")
        print(f"  Status Word: {hex(status2['status_word']) if status2['status_word'] else 'N/A'}")
        print(f"  Actual RPM: {status2['actual_rpm'] if status2['actual_rpm'] else 'N/A'}")
        print(f"  High-res RPM: {status2['actual_rpm_high_res']:.3f}" if status2['actual_rpm_high_res'] else "  High-res RPM: N/A")
        print(f"  Position: {status2['actual_position'] if status2['actual_position'] else 'N/A'}")
        print(f"  Current: {status2['actual_current']:.2f}A" if status2['actual_current'] else "  Current: N/A")
        print(f"  DC Voltage: {status2['dc_voltage']}V" if status2['dc_voltage'] else "  DC Voltage: N/A")
        print(f"  Temperature: {status2['temperature']}°C" if status2['temperature'] else "  Temperature: N/A")
        print(f"  Error: {'Yes' if status2['has_error'] else 'No'}")
        if status2['error_code']:
            print(f"  Error Code: {hex(status2['error_code'])}")
        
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
        print("\n" + "="*70)
        print("ROBOT KEYBOARD CONTROL WITH PID")
        print("="*70)
        print("Movement Controls:")
        print("  ↑ / W       - Move Forward")
        print("  ↓ / S       - Move Backward")  
        print("  ← / A       - Turn Left (gentle)")
        print("  → / D       - Turn Right (gentle)")
        print("  Q           - Spin Left (in place)")
        print("  E           - Spin Right (in place)")
        print("  Space       - Stop Robot")
        print("  Z           - Emergency Stop")
        print("  R           - Release Emergency Stop")
        print()
        print("Speed Controls:")
        print("  + / =       - Increase Speed")
        print("  - / _       - Decrease Speed")
        print()
        print("PID Controls:")
        print("  V           - Toggle PID Control")
        print("  1           - Increase Kp (Proportional)")
        print("  2           - Increase Ki (Integral)")
        print("  3           - Increase Kd (Derivative)")
        print()
        print("Plotting Controls:")
        print("  F           - Start/Stop Real-time Plotting")
        print("  G           - Clear Plot Data")
        print()
        print("Motor Controls:")
        print("  I           - Initialize Motors")
        print("  O           - Enable Motors")
        print("  P           - Disable Motors")
        print("  T           - Get Comprehensive Status")
        print("  C           - Clear Errors")
        print()
        print("Other:")
        print("  H           - Show this help")
        print("  X           - Exit Program")
        print("="*70)
        print(f"Current Speed: {self.current_speed} RPM")
        print(f"Speed Range: {self.min_speed} - {self.max_speed} RPM")
        print(f"Motors Initialized: {'Yes' if self.motors_initialized else 'No'}")
        print(f"Motors Enabled: {'Yes' if self.motors_enabled else 'No'}")
        print(f"PID Control: {'Enabled' if self.pid_enabled else 'Disabled'}")
        print(f"Real-time Plotting: {'Enabled' if self.plot_enabled else 'Disabled'}")
        print(f"PID Gains: Kp={self.kp:.2f}, Ki={self.ki:.2f}, Kd={self.kd:.2f}")
        print("="*70)
    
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
                    elif key == 'Q':
                        self.spin_left()
                    elif key == 'E':
                        self.spin_right()
                    elif key == ' ':  # Space bar
                        self.stop_robot()
                    elif key == 'Z':
                        self.emergency_stop()
                    elif key == 'R':
                        self.release_emergency_stop()
                    
                    # Speed control
                    elif key in ['+', '=']:
                        self.increase_speed()
                    elif key in ['-', '_']:
                        self.decrease_speed()
                    
                    # PID control
                    elif key == 'V':
                        self.toggle_pid_control()
                    elif key == '1':
                        self.adjust_pid_gains('P')
                    elif key == '2':
                        self.adjust_pid_gains('I')
                    elif key == '3':
                        self.adjust_pid_gains('D')
                    
                    # Plotting control
                    elif key == 'F':
                        if self.plot_enabled:
                            self.stop_plotting()
                        else:
                            self.start_plotting()
                    elif key == 'G':
                        self.clear_plot_data()
                    
                    # Motor control
                    elif key == 'I':
                        self.initialize_motors()
                    elif key == 'O':
                        self.enable_motors()
                    elif key == 'P':
                        self.disable_motors()
                    elif key == 'T':
                        self.get_status()
                    elif key == 'C':
                        self.clear_errors()
                    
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
        print("Shutting down robot...")
        self.stop_plotting()  # Stop plotting if running
        self.stop_robot()
        time.sleep(0.5)
        self.disable_motors()
    
    def close(self):
        """Close CAN bus connection"""
        L2DBMotorDriver.close_bus()


def main():
    """Main function"""
    # Configuration
    CAN_INTERFACE = 'socketcan'  # Use 'socketcan' for Linux
    CAN_CHANNEL = 'can0'         # CAN interface name
    MOTOR1_ID = 1                # First motor node ID (second motor will be ID+1)
    
    robot = None
    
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
        import traceback
        traceback.print_exc()
    finally:
        if robot:
            try:
                robot.close()
            except:
                pass
        print("Robot controller closed")


if __name__ == "__main__":
    main()