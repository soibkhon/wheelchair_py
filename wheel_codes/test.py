#!/usr/bin/env python3
"""
L2DB Series Dual Motor Control via CAN Bus
Controls two motors via CANopen SDO protocol
Motor 2 ID = Motor 1 ID + 1
"""

import can
import time
import struct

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
        print(f"Motor {self.node_id} - Sent SDO Write: Index=0x{index:04X}, Sub=0x{subindex:02X}, Data=0x{data:08X}")
        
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
        print(f"Motor {self.node_id} - Sent SDO Read: Index=0x{index:04X}, Sub=0x{subindex:02X}")
        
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
                print(f"Motor {self.node_id} - Received response: {' '.join(f'{b:02X}' for b in message.data)}")
                return message
        print(f"Motor {self.node_id} - No response received (timeout)")
        return None
    
    def set_can_id(self, can_id):
        """Set CAN ID (needed when SW3 is all OFF)"""
        print(f"Motor {self.node_id} - Setting CAN ID to {can_id}")
        response = self.send_sdo_write(0x6510, 0x0F, can_id, 1)
        return response is not None
    
    def set_operation_mode(self, mode):
        """
        Set operation mode
        Args:
            mode: 3 = Speed mode with Acc/Dec
        """
        print(f"Motor {self.node_id} - Setting operation mode to {mode}")
        response = self.send_sdo_write(0x6060, 0x00, mode, 1)
        return response is not None
    
    def set_control_word(self, control_word):
        """
        Set control word
        Args:
            control_word: 0x06=Disable, 0x0F=Enable, 0x86=Clear alarm
        """
        print(f"Motor {self.node_id} - Setting control word to 0x{control_word:04X}")
        response = self.send_sdo_write(0x6040, 0x00, control_word, 2)
        return response is not None
    
    def set_target_velocity_rpm(self, rpm):
        """
        Set target velocity in RPM
        Args:
            rpm: Target speed in RPM (signed 16-bit)
        """
        print(f"Motor {self.node_id} - Setting target velocity to {rpm} RPM")
        # Convert to signed 16-bit value
        if rpm < 0:
            rpm_value = (1 << 16) + rpm  # Two's complement for negative values
        else:
            rpm_value = rpm
        response = self.send_sdo_write(0x2FF0, 0x09, rpm_value, 2)
        return response is not None
    
    def set_target_velocity_dec(self, rpm):
        """
        Set target velocity using DEC format
        Args:
            rpm: Target speed in RPM
        """
        # Conversion formula from datasheet: [DEC]=([rpm]*512*4096)/1875
        dec_value = int((rpm * 512 * 4096) / 1875)
        print(f"Motor {self.node_id} - Setting target velocity to {rpm} RPM (DEC: {dec_value})")
        
        # Handle negative values (32-bit signed)
        if dec_value < 0:
            dec_value = (1 << 32) + dec_value
        
        response = self.send_sdo_write(0x60FF, 0x00, dec_value, 4)
        return response is not None
    
    def get_status_word(self):
        """Get driver status word"""
        print(f"Motor {self.node_id} - Reading status word")
        response = self.send_sdo_read(0x6041, 0x00)
        if response and len(response.data) >= 8:
            status = response.data[4] | (response.data[5] << 8)
            print(f"Motor {self.node_id} - Status word: 0x{status:04X}")
            return status
        return None
    
    def initialize_motor(self):
        """Initialize motor for operation"""
        print(f"Motor {self.node_id} - Initializing...")
        
        # Step 1: Set CAN ID (since SW3 is all OFF)
        if not self.set_can_id(self.node_id):
            print(f"Motor {self.node_id} - Failed to set CAN ID")
            return False
        
        time.sleep(0.1)
        
        # Step 2: Set operation mode to speed mode with acceleration/deceleration
        if not self.set_operation_mode(3):
            print(f"Motor {self.node_id} - Failed to set operation mode")
            return False
        
        time.sleep(0.1)
        
        # Step 3: Clear any alarms
        if not self.set_control_word(0x86):
            print(f"Motor {self.node_id} - Failed to clear alarms")
            return False
        
        time.sleep(0.1)
        
        print(f"Motor {self.node_id} - Initialized successfully")
        return True
    
    def enable_motor(self):
        """Enable motor for operation"""
        print(f"Motor {self.node_id} - Enabling...")
        return self.set_control_word(0x0F)
    
    def disable_motor(self):
        """Disable motor"""
        print(f"Motor {self.node_id} - Disabling...")
        return self.set_control_word(0x06)
    
    def stop_motor(self):
        """Stop motor by setting velocity to 0"""
        print(f"Motor {self.node_id} - Stopping...")
        return self.set_target_velocity_rpm(0)
    
    @classmethod
    def close_bus(cls):
        """Close the shared CAN bus connection"""
        if hasattr(cls, '_bus_instance'):
            cls._bus_instance.shutdown()
            delattr(cls, '_bus_instance')
            print("CAN bus connection closed")


class DualMotorController:
    def __init__(self, interface='socketcan', channel='can0', motor1_id=1):
        """
        Initialize dual motor controller
        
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
        
        print(f"Dual motor controller initialized - Motor 1 ID: {self.motor1_id}, Motor 2 ID: {self.motor2_id}")
    
    def initialize_motors(self):
        """Initialize both motors"""
        print("Initializing both motors...")
        
        motor1_ok = self.motor1.initialize_motor()
        time.sleep(0.2)
        motor2_ok = self.motor2.initialize_motor()
        
        if motor1_ok and motor2_ok:
            print("Both motors initialized successfully")
            return True
        else:
            print(f"Motor initialization failed - Motor 1: {'OK' if motor1_ok else 'FAIL'}, Motor 2: {'OK' if motor2_ok else 'FAIL'}")
            return False
    
    def enable_motors(self):
        """Enable both motors"""
        print("Enabling both motors...")
        
        motor1_ok = self.motor1.enable_motor()
        time.sleep(0.1)
        motor2_ok = self.motor2.enable_motor()
        
        return motor1_ok and motor2_ok
    
    def disable_motors(self):
        """Disable both motors"""
        print("Disabling both motors...")
        
        motor1_ok = self.motor1.disable_motor()
        time.sleep(0.1)
        motor2_ok = self.motor2.disable_motor()
        
        return motor1_ok and motor2_ok
    
    def stop_motors(self):
        """Stop both motors"""
        print("Stopping both motors...")
        
        motor1_ok = self.motor1.stop_motor()
        time.sleep(0.1)
        motor2_ok = self.motor2.stop_motor()
        
        return motor1_ok and motor2_ok
    
    def set_velocities(self, motor1_rpm, motor2_rpm):
        """Set velocities for both motors"""
        print(f"Setting velocities - Motor 1: {motor1_rpm} RPM, Motor 2: {motor2_rpm} RPM")
        
        motor1_ok = self.motor1.set_target_velocity_rpm(motor1_rpm)
        time.sleep(0.1)
        motor2_ok = self.motor2.set_target_velocity_rpm(motor2_rpm)
        
        return motor1_ok and motor2_ok
    
    def get_status(self):
        """Get status of both motors"""
        print("Reading status of both motors...")
        
        status1 = self.motor1.get_status_word()
        time.sleep(0.1)
        status2 = self.motor2.get_status_word()
        
        return status1, status2
    
    def run_dual_motor_test(self, motor1_rpm=10, motor2_rpm=20, duration=3):
        """
        Run dual motor test
        
        Args:
            motor1_rpm: Speed for motor 1 in RPM
            motor2_rpm: Speed for motor 2 in RPM
            duration: Duration in seconds
        """
        print(f"Starting dual motor test:")
        print(f"Motor 1: {motor1_rpm} RPM, Motor 2: {motor2_rpm} RPM for {duration} seconds")
        
        try:
            # Initialize motors
            if not self.initialize_motors():
                print("Motor initialization failed")
                return False
            
            # Enable motors
            if not self.enable_motors():
                print("Failed to enable motors")
                return False
            
            time.sleep(0.5)
            
            # Set target velocities
            if not self.set_velocities(motor1_rpm, motor2_rpm):
                print("Failed to set target velocities")
                return False
            
            # Check status
            status1, status2 = self.get_status()
            
            if status1 is not None and (status1 & 0x0008):
                print("Motor 1 error detected!")
                return False
            if status2 is not None and (status2 & 0x0008):
                print("Motor 2 error detected!")
                return False
            
            print("Both motors running normally")
            
            # Run for specified duration
            print(f"Motors running - Motor 1: {motor1_rpm} RPM, Motor 2: {motor2_rpm} RPM...")
            time.sleep(duration)
            
            # Stop motors
            if not self.stop_motors():
                print("Failed to stop motors")
            
            time.sleep(1)
            
            # Disable motors
            if not self.disable_motors():
                print("Failed to disable motors")
            
            print("Dual motor test completed successfully")
            return True
            
        except Exception as e:
            print(f"Error during dual motor test: {e}")
            # Try to disable motors in case of error
            try:
                self.disable_motors()
            except:
                pass
            return False
    
    def run_synchronized_test(self, rpm=50, duration=5):
        """Run both motors at the same speed"""
        return self.run_dual_motor_test(-rpm, rpm, duration)
    
    def run_differential_test(self, base_rpm=30, diff_rpm=20, duration=5):
        """Run motors at different speeds (useful for differential drive)"""
        return self.run_dual_motor_test(base_rpm - diff_rpm//2, base_rpm + diff_rpm//2, duration)
    
    def close(self):
        """Close CAN bus connection"""
        L2DBMotorController.close_bus()


def main():
    # Configuration
    CAN_INTERFACE = 'socketcan'  # Use 'socketcan' for Linux
    CAN_CHANNEL = 'can0'         # CAN interface name
    MOTOR1_ID = 1                # First motor node ID (second motor will be ID+1)
    
    try:
        # Create dual motor controller
        controller = DualMotorController(
            interface=CAN_INTERFACE,
            channel=CAN_CHANNEL,
            motor1_id=MOTOR1_ID
        )
        
        print("\n=== Running Synchronized Test ===")
        success1 = controller.run_synchronized_test(rpm=20, duration=4)
        
        
    except Exception as e:
        print(f"Error: {e}")
    finally:
        try:
            controller.close()
        except:
            pass

if __name__ == "__main__":
    main()