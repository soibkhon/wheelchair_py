#!/usr/bin/env python3
"""
Robot Diagnostics Script
Tests basic motor functionality step by step to identify issues
"""

import time
import sys
from l2db_motor_driver import L2DBMotorDriver


class RobotDiagnostics:
    """Diagnostic tools for robot troubleshooting"""
    
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """Initialize diagnostics"""
        self.motor1_id = motor1_id
        self.motor2_id = motor1_id + 1
        
        print(f"=== ROBOT DIAGNOSTICS ===")
        print(f"CAN Interface: {interface}")
        print(f"CAN Channel: {channel}")
        print(f"Motor 1 ID: {motor1_id}")
        print(f"Motor 2 ID: {motor1_id + 1}")
        print("=" * 40)
        
        try:
            self.motor1 = L2DBMotorDriver(interface, channel, self.motor1_id)
            self.motor2 = L2DBMotorDriver(interface, channel, self.motor2_id)
            print("✓ Motor drivers created successfully")
        except Exception as e:
            print(f"✗ Failed to create motor drivers: {e}")
            sys.exit(1)
    
    def test_can_communication(self):
        """Test basic CAN communication"""
        print("\n--- Testing CAN Communication ---")
        
        # Try to read status from both motors
        print("Testing Motor 1 communication...")
        status1 = self.motor1.get_status_word()
        if status1 is not None:
            print(f"✓ Motor 1 responds - Status: {hex(status1)}")
        else:
            print("✗ Motor 1 not responding")
        
        print("Testing Motor 2 communication...")
        status2 = self.motor2.get_status_word()
        if status2 is not None:
            print(f"✓ Motor 2 responds - Status: {hex(status2)}")
        else:
            print("✗ Motor 2 not responding")
        
        return status1 is not None, status2 is not None
    
    def test_initialization(self):
        """Test motor initialization sequence"""
        print("\n--- Testing Motor Initialization ---")
        
        print("Initializing Motor 1...")
        init1_ok = self.motor1.initialize()
        print(f"Motor 1 initialization: {'✓ OK' if init1_ok else '✗ FAILED'}")
        
        time.sleep(0.2)
        
        print("Initializing Motor 2...")
        init2_ok = self.motor2.initialize()
        print(f"Motor 2 initialization: {'✓ OK' if init2_ok else '✗ FAILED'}")
        
        return init1_ok, init2_ok
    
    def test_enable_disable(self):
        """Test motor enable/disable"""
        print("\n--- Testing Motor Enable/Disable ---")
        
        print("Enabling Motor 1...")
        enable1_ok = self.motor1.enable()
        print(f"Motor 1 enable: {'✓ OK' if enable1_ok else '✗ FAILED'}")
        
        time.sleep(0.1)
        
        print("Enabling Motor 2...")
        enable2_ok = self.motor2.enable()
        print(f"Motor 2 enable: {'✓ OK' if enable2_ok else '✗ FAILED'}")
        
        # Check status after enabling
        time.sleep(0.2)
        status1 = self.motor1.get_status_word()
        status2 = self.motor2.get_status_word()
        
        print(f"Motor 1 status after enable: {hex(status1) if status1 else 'N/A'}")
        print(f"Motor 2 status after enable: {hex(status2) if status2 else 'N/A'}")
        
        return enable1_ok, enable2_ok
    
    def test_basic_movement(self):
        """Test basic motor movement"""
        print("\n--- Testing Basic Movement ---")
        
        test_speed = 10  # Low speed for safety
        
        print(f"Setting Motor 1 to {test_speed} RPM...")
        move1_ok = self.motor1.set_target_velocity_rpm(test_speed)
        print(f"Motor 1 command sent: {'✓ OK' if move1_ok else '✗ FAILED'}")
        
        time.sleep(0.1)
        
        print(f"Setting Motor 2 to {test_speed} RPM...")
        move2_ok = self.motor2.set_target_velocity_rpm(test_speed)
        print(f"Motor 2 command sent: {'✓ OK' if move2_ok else '✗ FAILED'}")
        
        # Wait and check actual velocities
        print("Waiting 2 seconds for motors to respond...")
        time.sleep(2.0)
        
        vel1 = self.motor1.get_actual_velocity()
        vel2 = self.motor2.get_actual_velocity()
        
        print(f"Motor 1 actual velocity: {vel1 if vel1 is not None else 'N/A'} RPM")
        print(f"Motor 2 actual velocity: {vel2 if vel2 is not None else 'N/A'} RPM")
        
        # Stop motors
        print("Stopping motors...")
        self.motor1.set_target_velocity_rpm(0)
        time.sleep(0.1)
        self.motor2.set_target_velocity_rpm(0)
        
        return move1_ok, move2_ok, vel1, vel2
    
    def check_errors(self):
        """Check for motor errors"""
        print("\n--- Checking for Errors ---")
        
        error1 = self.motor1.has_error()
        error2 = self.motor2.has_error()
        
        print(f"Motor 1 has error: {'YES' if error1 else 'NO'}")
        print(f"Motor 2 has error: {'YES' if error2 else 'NO'}")
        
        if error1 or error2:
            print("Attempting to clear errors...")
            clear1 = self.motor1.clear_errors()
            time.sleep(0.1)
            clear2 = self.motor2.clear_errors()
            
            print(f"Motor 1 error clear: {'✓ OK' if clear1 else '✗ FAILED'}")
            print(f"Motor 2 error clear: {'✓ OK' if clear2 else '✗ FAILED'}")
        
        return error1, error2
    
    def detailed_status(self):
        """Get detailed status information"""
        print("\n--- Detailed Status ---")
        
        for motor_num, motor in enumerate([self.motor1, self.motor2], 1):
            print(f"\nMotor {motor_num} (ID {motor.node_id}):")
            
            status = motor.get_status_word()
            velocity = motor.get_actual_velocity()
            error = motor.has_error()
            ready = motor.is_ready()
            
            print(f"  Status Word: {hex(status) if status else 'N/A'}")
            print(f"  Actual Velocity: {velocity if velocity is not None else 'N/A'} RPM")
            print(f"  Has Error: {'YES' if error else 'NO'}")
            print(f"  Is Ready: {'YES' if ready else 'NO'}")
            
            if status:
                # Decode status bits
                print(f"  Status Bits:")
                print(f"    Ready to switch on: {'YES' if (status & 0x0001) else 'NO'}")
                print(f"    Switched on: {'YES' if (status & 0x0002) else 'NO'}")
                print(f"    Operation enabled: {'YES' if (status & 0x0004) else 'NO'}")
                print(f"    Fault: {'YES' if (status & 0x0008) else 'NO'}")
                print(f"    Voltage enabled: {'YES' if (status & 0x0010) else 'NO'}")
                print(f"    Quick stop: {'YES' if (status & 0x0020) else 'NO'}")
                print(f"    Switch on disabled: {'YES' if (status & 0x0040) else 'NO'}")
                print(f"    Warning: {'YES' if (status & 0x0080) else 'NO'}")
    
    def run_full_diagnostics(self):
        """Run complete diagnostic sequence"""
        print("Starting full robot diagnostics...\n")
        
        # Test 1: CAN Communication
        comm1_ok, comm2_ok = self.test_can_communication()
        if not (comm1_ok and comm2_ok):
            print("\n❌ CRITICAL: CAN communication failed!")
            print("Check:")
            print("- CAN interface is up (sudo ip link set can0 up type can bitrate 1000000)")
            print("- Motor power is on")
            print("- CAN cables are connected")
            print("- Motor IDs are correct")
            return False
        
        # Test 2: Check for errors first
        self.check_errors()
        
        # Test 3: Initialization
        init1_ok, init2_ok = self.test_initialization()
        if not (init1_ok and init2_ok):
            print("\n⚠️  WARNING: Motor initialization failed!")
            print("Some motors may not be properly configured")
        
        # Test 4: Enable motors
        enable1_ok, enable2_ok = self.test_enable_disable()
        if not (enable1_ok and enable2_ok):
            print("\n⚠️  WARNING: Motor enable failed!")
            print("Motors may have errors or need initialization")
        
        # Test 5: Basic movement
        move1_ok, move2_ok, vel1, vel2 = self.test_basic_movement()
        
        # Test 6: Detailed status
        self.detailed_status()
        
        # Final assessment
        print("\n" + "=" * 50)
        print("DIAGNOSTIC SUMMARY")
        print("=" * 50)
        
        if comm1_ok and comm2_ok:
            print("✓ CAN Communication: OK")
        else:
            print("✗ CAN Communication: FAILED")
        
        if init1_ok and init2_ok:
            print("✓ Motor Initialization: OK")
        else:
            print("⚠ Motor Initialization: PARTIAL/FAILED")
        
        if enable1_ok and enable2_ok:
            print("✓ Motor Enable: OK")
        else:
            print("⚠ Motor Enable: PARTIAL/FAILED")
        
        if move1_ok and move2_ok:
            print("✓ Movement Commands: OK")
        else:
            print("✗ Movement Commands: FAILED")
        
        if vel1 and vel2 and (abs(vel1) > 1 or abs(vel2) > 1):
            print("✓ Actual Movement: DETECTED")
        else:
            print("✗ Actual Movement: NOT DETECTED")
        
        print("=" * 50)
        
        # Troubleshooting suggestions
        if not (vel1 and vel2 and (abs(vel1) > 1 or abs(vel2) > 1)):
            print("\n🔧 TROUBLESHOOTING SUGGESTIONS:")
            print("1. Check motor power supply")
            print("2. Verify motor connections")
            print("3. Check if motors are mechanically stuck")
            print("4. Verify CAN bus termination")
            print("5. Check motor driver settings/DIP switches")
            print("6. Try manually rotating motors to check for mechanical issues")
            print("7. Check if emergency stop is activated")
            print("8. Verify motor driver firmware compatibility")
        
        return True
    
    def interactive_test(self):
        """Interactive testing mode"""
        print("\n--- Interactive Test Mode ---")
        print("Commands:")
        print("  f <speed> - Move forward at speed RPM")
        print("  b <speed> - Move backward at speed RPM")
        print("  s - Stop motors")
        print("  q - Quit")
        
        # Initialize and enable motors first
        self.motor1.initialize()
        time.sleep(0.1)
        self.motor2.initialize()
        time.sleep(0.1)
        self.motor1.enable()
        time.sleep(0.1)
        self.motor2.enable()
        time.sleep(0.1)
        
        while True:
            try:
                cmd = input("\nEnter command: ").strip().lower()
                
                if cmd == 'q':
                    break
                elif cmd == 's':
                    self.motor1.set_target_velocity_rpm(0)
                    self.motor2.set_target_velocity_rpm(0)
                    print("Motors stopped")
                elif cmd.startswith('f '):
                    try:
                        speed = int(cmd.split()[1])
                        self.motor1.set_target_velocity_rpm(-speed)  # Left wheel
                        time.sleep(0.05)
                        self.motor2.set_target_velocity_rpm(speed)   # Right wheel
                        print(f"Moving forward at {speed} RPM")
                    except ValueError:
                        print("Invalid speed value")
                elif cmd.startswith('b '):
                    try:
                        speed = int(cmd.split()[1])
                        self.motor1.set_target_velocity_rpm(speed)   # Left wheel
                        time.sleep(0.05)
                        self.motor2.set_target_velocity_rpm(-speed)  # Right wheel
                        print(f"Moving backward at {speed} RPM")
                    except ValueError:
                        print("Invalid speed value")
                else:
                    print("Unknown command")
                    
                # Show current velocities
                time.sleep(0.5)
                vel1 = self.motor1.get_actual_velocity()
                vel2 = self.motor2.get_actual_velocity()
                print(f"Current velocities - M1: {vel1}, M2: {vel2}")
                
            except KeyboardInterrupt:
                break
        
        # Stop motors before exit
        self.motor1.set_target_velocity_rpm(0)
        self.motor2.set_target_velocity_rpm(0)
    
    def close(self):
        """Cleanup"""
        try:
            self.motor1.set_target_velocity_rpm(0)
            self.motor2.set_target_velocity_rpm(0)
            time.sleep(0.1)
            self.motor1.disable()
            self.motor2.disable()
        except:
            pass
        L2DBMotorDriver.close_bus()


def main():
    """Main diagnostic function"""
    print("Robot Diagnostics Tool")
    print("This will help identify why your robot isn't moving\n")
    
    # Configuration - adjust these to match your setup
    CAN_INTERFACE = 'socketcan'
    CAN_CHANNEL = 'can0'
    MOTOR1_ID = 1
    
    diagnostics = None
    
    try:
        diagnostics = RobotDiagnostics(
            interface=CAN_INTERFACE,
            channel=CAN_CHANNEL,
            motor1_id=MOTOR1_ID
        )
        
        # Run full diagnostics
        success = diagnostics.run_full_diagnostics()
        
        if success:
            # Offer interactive testing
            response = input("\nWould you like to run interactive tests? (y/n): ")
            if response.lower() == 'y':
                diagnostics.interactive_test()
        
    except KeyboardInterrupt:
        print("\nDiagnostics interrupted by user")
    except Exception as e:
        print(f"Diagnostics error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if diagnostics:
            diagnostics.close()
        print("\nDiagnostics completed")


if __name__ == "__main__":
    main()