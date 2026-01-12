#!/usr/bin/env python3
"""
L2DB Servo Controller CAN Bus PID Tuner
========================================

This script provides CAN bus communication and PID tuning functionality
for the L2DB Series Servo Hub Driver from AMPS Intelligent Technology.

Requirements:
    pip install python-can matplotlib numpy scipy

Usage:
    python l2db_pid_tuner.py --interface socketcan --channel can0 --node_id 1
    python l2db_pid_tuner.py frequency --freq_start 0.1 --freq_end 10

Author: Assistant
License: MIT
"""

import can
import time
import struct
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import threading
import argparse
import logging
import sys
from dataclasses import dataclass
from typing import Optional, Dict, List, Tuple
from enum import IntEnum
import json
from pathlib import Path

# Configure logging
logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)

class CANCommands(IntEnum):
    """CAN SDO Command Codes"""
    READ_1BYTE = 0x4F
    READ_2BYTE = 0x4B
    READ_4BYTE = 0x43
    WRITE_1BYTE = 0x2F
    WRITE_2BYTE = 0x2B
    WRITE_4BYTE = 0x23
    RESPONSE_OK = 0x60
    RESPONSE_ERROR = 0x80

@dataclass
class PIDParameters:
    """PID Parameter Storage"""
    kvp0: int = 100  # Speed loop P gain
    kvi0: int = 50   # Speed loop I gain
    kpp0: int = 200  # Position loop P gain
    feedforward: int = 0  # Position feedforward
    
class L2DBCANInterface:
    """CAN Bus Interface for L2DB Servo Controller"""
    
    # Object dictionary addresses (Index, SubIndex)
    OBJ_DICT = {
        'operation_mode': (0x6060, 0x00),
        'control_word': (0x6040, 0x00),
        'status_word': (0x6041, 0x00),
        'actual_position': (0x6063, 0x00),
        'actual_velocity_rpm': (0x60F9, 0x18),
        'actual_velocity_0001rpm': (0x60F9, 0x19),
        'actual_current': (0x6078, 0x00),
        'target_velocity_rpm': (0x2FF0, 0x09),
        'target_velocity_dec': (0x60FF, 0x00),
        'target_position': (0x607A, 0x00),
        'kvp0_speed_p_gain': (0x60F9, 0x01),
        'kvi0_speed_i_gain': (0x60F9, 0x02),
        'kpp0_position_p_gain': (0x60FB, 0x01),
        'position_feedforward': (0x60FB, 0x02),
        'max_speed': (0x6080, 0x00),
        'acceleration': (0x6083, 0x00),
        'deceleration': (0x6084, 0x00),
        'emergency_stop': (0x605A, 0x11),
        'save_parameters': (0x2FE5, 0x05),
        'driver_error_code': (0x2601, 0x00),
        'following_error': (0x60F4, 0x00),
        'actual_temperature': (0x60F7, 0x0B),
        'bus_voltage': (0x60F7, 0x12),
    }
    
    def __init__(self, interface: str = 'socketcan', channel: str = 'can0', 
                 node_id: int = 1, baudrate: int = 500000):
        """
        Initialize CAN interface
        
        Args:
            interface: CAN interface type ('socketcan', 'pcan', 'vector', etc.)
            channel: CAN channel identifier
            node_id: Motor node ID (1-15)
            baudrate: CAN baudrate (500000 or 1000000)
        """
        self.node_id = node_id
        self.tx_id = 0x600 + node_id  # SDO Transmit ID
        self.rx_id = 0x580 + node_id  # SDO Receive ID
        self.pdo_id = 0x180 + node_id  # PDO ID for auto-upload
        
        try:
            # Create CAN bus instance
            self.bus = can.interface.Bus(
                interface=interface,
                channel=channel,
                baudrate=baudrate
            )
            logger.info(f"CAN bus initialized: {interface}:{channel} @ {baudrate} bps")
            
            # Start message listener thread
            self.running = True
            self.response_data = {}
            self.listener_thread = threading.Thread(target=self._message_listener, daemon=True)
            self.listener_thread.start()
            
        except Exception as e:
            logger.error(f"Failed to initialize CAN bus: {e}")
            raise
    
    def _message_listener(self):
        """Background thread to listen for CAN messages"""
        while self.running:
            try:
                message = self.bus.recv(timeout=0.1)
                if message and message.arbitration_id == self.rx_id:
                    self._process_sdo_response(message)
                elif message and message.arbitration_id == self.pdo_id:
                    # Handle PDO messages if needed
                    logger.debug(f"PDO received: {message}")
            except can.CanError as e:
                if self.running:
                    logger.error(f"CAN error in listener: {e}")
            except Exception as e:
                if self.running:
                    logger.error(f"Message listener error: {e}")
                    # Add small delay to prevent rapid error loops
                    time.sleep(0.1)
    
    def _process_sdo_response(self, message: can.Message):
        """Process SDO response messages"""
        if len(message.data) < 4:
            return
            
        cmd = message.data[0]
        index = struct.unpack('<H', message.data[1:3])[0]
        subindex = message.data[3]
        
        key = (index, subindex)
        
        try:
            if cmd == 0x4F:  # Read 1 byte response
                value = struct.unpack('<b', message.data[4:5])[0]  # signed byte
            elif cmd == 0x4B:  # Read 2 byte response
                value = struct.unpack('<h', message.data[4:6])[0]  # signed short
            elif cmd == 0x43:  # Read 4 byte response
                value = struct.unpack('<i', message.data[4:8])[0]  # signed int
            elif cmd == 0x60:  # Write successful
                value = "OK"
            elif cmd == 0x80:  # Error response
                error_code = struct.unpack('<I', message.data[4:8])[0] if len(message.data) >= 8 else 0
                value = f"ERROR_{error_code:08X}"
                logger.warning(f"SDO Error for {hex(index)}:{hex(subindex)} - Code: 0x{error_code:08X}")
            else:
                logger.debug(f"Unknown SDO command: 0x{cmd:02X}")
                return
                
            self.response_data[key] = value
            logger.debug(f"Received: {hex(index)}:{hex(subindex)} = {value}")
            
        except struct.error as e:
            logger.error(f"Failed to unpack SDO response: {e}")
        except Exception as e:
            logger.error(f"Error processing SDO response: {e}")
    
    def read_object(self, obj_name: str, timeout: float = 1.0) -> Optional[int]:
        """
        Read object from controller
        
        Args:
            obj_name: Object name from OBJ_DICT
            timeout: Response timeout in seconds
            
        Returns:
            Object value or None if failed
        """
        if obj_name not in self.OBJ_DICT:
            logger.error(f"Unknown object: {obj_name}")
            return None
            
        index, subindex = self.OBJ_DICT[obj_name]
        
        # Send read request
        data = bytearray(8)
        data[0] = 0x40  # Read command
        data[1:3] = struct.pack('<H', index)
        data[3] = subindex
        
        message = can.Message(
            arbitration_id=self.tx_id,
            data=data,
            is_extended_id=False
        )
        
        try:
            self.bus.send(message)
            
            # Wait for response
            start_time = time.time()
            key = (index, subindex)
            
            while time.time() - start_time < timeout:
                if key in self.response_data:
                    value = self.response_data.pop(key)
                    logger.debug(f"Read {obj_name}: {value}")
                    return value
                time.sleep(0.01)
                
            logger.warning(f"Read timeout for {obj_name}")
            return None
            
        except Exception as e:
            logger.error(f"Failed to read {obj_name}: {e}")
            return None
    
    def write_object(self, obj_name: str, value: int, timeout: float = 1.0) -> bool:
        """
        Write object to controller
        
        Args:
            obj_name: Object name from OBJ_DICT
            value: Value to write
            timeout: Response timeout in seconds
            
        Returns:
            True if successful, False otherwise
        """
        if obj_name not in self.OBJ_DICT:
            logger.error(f"Unknown object: {obj_name}")
            return False
            
        index, subindex = self.OBJ_DICT[obj_name]
        
        # Determine data size and command based on value range
        try:
            if -128 <= value <= 127:  # 1 byte signed
                cmd = CANCommands.WRITE_1BYTE
                data_bytes = struct.pack('<b', value)
            elif 0 <= value <= 255:  # 1 byte unsigned
                cmd = CANCommands.WRITE_1BYTE
                data_bytes = struct.pack('<B', value)
            elif -32768 <= value <= 32767:  # 2 bytes signed
                cmd = CANCommands.WRITE_2BYTE
                data_bytes = struct.pack('<h', value)
            elif 0 <= value <= 65535:  # 2 bytes unsigned
                cmd = CANCommands.WRITE_2BYTE
                data_bytes = struct.pack('<H', value)
            elif -2147483648 <= value <= 2147483647:  # 4 bytes signed
                cmd = CANCommands.WRITE_4BYTE
                data_bytes = struct.pack('<i', value)
            else:  # 4 bytes unsigned
                cmd = CANCommands.WRITE_4BYTE
                data_bytes = struct.pack('<I', value & 0xFFFFFFFF)
        except struct.error as e:
            logger.error(f"Failed to pack value {value}: {e}")
            return False
        
        # Prepare message
        data = bytearray(8)
        data[0] = cmd
        data[1:3] = struct.pack('<H', index)
        data[3] = subindex
        data[4:4+len(data_bytes)] = data_bytes
        
        message = can.Message(
            arbitration_id=self.tx_id,
            data=data,
            is_extended_id=False
        )
        
        try:
            self.bus.send(message)
            
            # Wait for response
            start_time = time.time()
            key = (index, subindex)
            
            while time.time() - start_time < timeout:
                if key in self.response_data:
                    response = self.response_data.pop(key)
                    success = response == "OK"
                    logger.debug(f"Write {obj_name}={value}: {'OK' if success else 'FAILED'}")
                    return success
                time.sleep(0.01)
                
            logger.warning(f"Write timeout for {obj_name}")
            return False
            
        except Exception as e:
            logger.error(f"Failed to write {obj_name}: {e}")
            return False
    
    def test_connection(self) -> bool:
        """Test CAN connection by reading status word"""
        logger.info("Testing CAN connection...")
        try:
            status = self.read_object('status_word', timeout=2.0)
            if status is not None:
                logger.info(f"Connection test successful. Status word: 0x{status:04X}")
                return True
            else:
                logger.error("Connection test failed - no response")
                return False
        except Exception as e:
            logger.error(f"Connection test failed: {e}")
            return False
    
    def close(self):
        """Close CAN interface"""
        self.running = False
        if hasattr(self, 'listener_thread'):
            self.listener_thread.join(timeout=1.0)
        if hasattr(self, 'bus'):
            self.bus.shutdown()
        logger.info("CAN interface closed")

class PIDTuner:
    """PID Tuning and Analysis Class"""
    
    def __init__(self, can_interface: L2DBCANInterface):
        self.can = can_interface
        self.data_buffer = {
            'time': [],
            'target': [],
            'actual': [],
            'error': [],
            'current': []
        }
        self.max_samples = 1000
        self.sampling = False
        
    def enable_motor(self) -> bool:
        """Enable motor operation"""
        logger.info("Enabling motor...")
        success = self.can.write_object('control_word', 0x0F)
        if success:
            logger.info("Motor enabled successfully")
        else:
            logger.error("Failed to enable motor")
        return success
    
    def disable_motor(self) -> bool:
        """Disable motor operation"""
        logger.info("Disabling motor...")
        success = self.can.write_object('control_word', 0x06)
        if success:
            logger.info("Motor disabled successfully")
        else:
            logger.error("Failed to disable motor")
        return success
    
    def emergency_stop(self) -> bool:
        """Emergency stop"""
        logger.warning("EMERGENCY STOP ACTIVATED!")
        return self.can.write_object('emergency_stop', 1)
    
    def set_operation_mode(self, mode: int) -> bool:
        """
        Set operation mode
        
        Args:
            mode: 1=Position, 3=Speed with Acc/Dec, 4=Torque
        """
        modes = {1: "Position", 3: "Speed", 4: "Torque"}
        logger.info(f"Setting operation mode to {modes.get(mode, 'Unknown')} ({mode})")
        return self.can.write_object('operation_mode', mode)
    
    def update_speed_pid(self, kvp0: int, kvi0: int) -> bool:
        """Update speed loop PID parameters"""
        logger.info(f"Updating speed PID: Kvp0={kvp0}, Kvi0={kvi0}")
        success1 = self.can.write_object('kvp0_speed_p_gain', kvp0)
        success2 = self.can.write_object('kvi0_speed_i_gain', kvi0)
        return success1 and success2
    
    def update_position_pid(self, kpp0: int, feedforward: int = 0) -> bool:
        """Update position loop PID parameters"""
        logger.info(f"Updating position PID: Kpp0={kpp0}, Feedforward={feedforward}")
        success1 = self.can.write_object('kpp0_position_p_gain', kpp0)
        success2 = self.can.write_object('position_feedforward', feedforward)
        return success1 and success2
    
    def set_target_speed(self, speed_rpm: int) -> bool:
        """Set target speed in RPM"""
        return self.can.write_object('target_velocity_rpm', speed_rpm)
    
    def set_target_position(self, position: int) -> bool:
        """Set target position"""
        return self.can.write_object('target_position', position)
    
    def get_status(self) -> Dict:
        """Get current motor status"""
        def safe_read(obj_name, default=0):
            """Safely read object and return numeric value or default"""
            try:
                value = self.can.read_object(obj_name)
                if value is None or isinstance(value, str):
                    return default
                return int(value) if isinstance(value, (int, float)) else default
            except (ValueError, TypeError):
                return default
        
        status = {
            'actual_speed': safe_read('actual_velocity_rpm', 0),
            'actual_position': safe_read('actual_position', 0),
            'actual_current': safe_read('actual_current', 0),
            'following_error': safe_read('following_error', 0),
            'status_word': safe_read('status_word', 0),
            'error_code': safe_read('driver_error_code', 0),
            'temperature': safe_read('actual_temperature', 0),
            'bus_voltage': safe_read('bus_voltage', 0)
        }
        return status
    
    def start_data_collection(self, duration: float = 10.0, sample_rate: float = 60.0):
        """
        Start collecting data for analysis
        
        Args:
            duration: Collection duration in seconds
            sample_rate: Sampling rate in Hz
        """
        logger.info(f"Starting data collection for {duration}s at {sample_rate}Hz")
        self.sampling = True
        self.data_buffer = {key: [] for key in self.data_buffer.keys()}
        
        def safe_read_numeric(obj_name, default=0.0):
            """Safely read numeric value from CAN"""
            try:
                value = self.can.read_object(obj_name)
                if value is None or isinstance(value, str):
                    return float(default)
                return float(value)
            except (ValueError, TypeError):
                return float(default)
        
        def collect_data():
            start_time = time.time()
            sample_period = 1.0 / sample_rate
            
            while self.sampling and (time.time() - start_time) < duration:
                current_time = time.time() - start_time
                
                # Read current values with safe conversion
                actual_speed = safe_read_numeric('actual_velocity_rpm', 0.0)
                target_speed = safe_read_numeric('target_velocity_rpm', 0.0)
                actual_current = safe_read_numeric('actual_current', 0.0)
                following_error = safe_read_numeric('following_error', 0.0)
                
                # Store data as float values
                self.data_buffer['time'].append(float(current_time))
                self.data_buffer['target'].append(float(target_speed))
                self.data_buffer['actual'].append(float(actual_speed))
                self.data_buffer['error'].append(float(following_error))
                self.data_buffer['current'].append(float(actual_current))
                
                # Limit buffer size
                if len(self.data_buffer['time']) > self.max_samples:
                    for key in self.data_buffer.keys():
                        self.data_buffer[key].pop(0)
                
                time.sleep(sample_period)
            
            self.sampling = False
            logger.info("Data collection completed")
        
        # Start collection in background thread
        collection_thread = threading.Thread(target=collect_data, daemon=True)
        collection_thread.start()
        return collection_thread
    
    def validate_data_buffer(self) -> bool:
        """Validate that data buffer contains numeric data"""
        try:
            for key, data_list in self.data_buffer.items():
                if not data_list:
                    continue
                # Try to convert to numpy array
                np.array(data_list, dtype=np.float64)
            return True
        except (ValueError, TypeError) as e:
            logger.error(f"Data validation failed: {e}")
            return False
    
    def clean_data_buffer(self):
        """Clean data buffer by converting all values to float"""
        try:
            for key in self.data_buffer.keys():
                cleaned_data = []
                for value in self.data_buffer[key]:
                    try:
                        if isinstance(value, str):
                            # Try to extract numeric part from error strings
                            import re
                            match = re.search(r'-?\d+\.?\d*', str(value))
                            if match:
                                cleaned_data.append(float(match.group()))
                            else:
                                cleaned_data.append(0.0)
                        else:
                            cleaned_data.append(float(value))
                    except (ValueError, TypeError):
                        cleaned_data.append(0.0)
                self.data_buffer[key] = cleaned_data
            logger.info("Data buffer cleaned successfully")
        except Exception as e:
            logger.error(f"Error cleaning data buffer: {e}")

    def stop_data_collection(self):
        """Stop data collection"""
        self.sampling = False
    
    def analyze_step_response(self) -> Dict:
        """Analyze step response characteristics"""
        if len(self.data_buffer['actual']) < 50:
            logger.warning("Insufficient data for analysis")
            return {}
        
        try:
            # Convert to numpy arrays with proper error handling
            actual = np.array(self.data_buffer['actual'], dtype=np.float64)
            target = np.array(self.data_buffer['target'], dtype=np.float64)
            time_data = np.array(self.data_buffer['time'], dtype=np.float64)
            
            # Validate data
            if len(actual) == 0 or len(target) == 0 or len(time_data) == 0:
                logger.warning("Empty data arrays")
                return {}
            
            # Check for NaN or infinite values
            if np.any(np.isnan(actual)) or np.any(np.isnan(target)) or np.any(np.isnan(time_data)):
                logger.warning("NaN values detected in data")
                return {}
            
            if np.any(np.isinf(actual)) or np.any(np.isinf(target)) or np.any(np.isinf(time_data)):
                logger.warning("Infinite values detected in data")
                return {}
            
            # Find step start
            target_diff = np.diff(target)
            if len(target_diff) == 0:
                logger.warning("Cannot compute target difference")
                return {}
            
            target_std = np.std(target_diff)
            if target_std == 0:
                logger.warning("No step detected - target is constant")
                return {}
            
            step_indices = np.where(np.abs(target_diff) > target_std * 3)[0]
            
            if len(step_indices) == 0:
                logger.warning("No step detected in data")
                return {}
            
            step_start = step_indices[0] + 1
            if step_start >= len(actual):
                logger.warning("Step start index out of bounds")
                return {}
            
            step_data = actual[step_start:]
            step_time = time_data[step_start:] - time_data[step_start]
            final_value = float(target[step_start])
            
            if len(step_data) < 20:
                logger.warning("Insufficient data after step")
                return {}
            
            # Calculate metrics
            metrics = {}
            
            # Rise time (10% to 90%)
            if final_value != 0:
                ten_percent = final_value * 0.1
                ninety_percent = final_value * 0.9
                
                rise_start_idx = np.where(step_data >= ten_percent)[0]
                rise_end_idx = np.where(step_data >= ninety_percent)[0]
                
                if len(rise_start_idx) > 0 and len(rise_end_idx) > 0:
                    metrics['rise_time'] = float(step_time[rise_end_idx[0]] - step_time[rise_start_idx[0]])
            
            # Overshoot
            max_value = np.max(step_data)
            if final_value > 0:
                metrics['overshoot_percent'] = float(max(0, (max_value - final_value) / final_value * 100))
            
            # Settling time (2% tolerance)
            tolerance = abs(final_value) * 0.02
            settled_indices = np.where(np.abs(step_data - final_value) <= tolerance)[0]
            
            if len(settled_indices) > 0:
                # Find last time it went outside tolerance
                unsettled_indices = np.where(np.abs(step_data - final_value) > tolerance)[0]
                if len(unsettled_indices) > 0:
                    metrics['settling_time'] = float(step_time[unsettled_indices[-1]])
                else:
                    metrics['settling_time'] = 0.0
            
            # Steady-state error
            if len(step_data) > 10:
                final_actual = np.mean(step_data[-10:])
                metrics['steady_state_error'] = float(abs(final_value - final_actual))
            
            logger.info(f"Step response analysis: {metrics}")
            return metrics
            
        except Exception as e:
            logger.error(f"Error in step response analysis: {e}")
            return {}
    
    def auto_tune_speed_loop(self, target_overshoot: float = 10.0, 
                           aggressiveness: str = 'moderate') -> PIDParameters:
        """
        Auto-tune speed loop using Ziegler-Nichols inspired method
        
        Args:
            target_overshoot: Desired overshoot percentage
            aggressiveness: 'conservative', 'moderate', or 'aggressive'
            
        Returns:
            Optimized PID parameters
        """
        logger.info(f"Starting auto-tune for speed loop (target overshoot: {target_overshoot}%)")
        
        # Aggressiveness factors
        factors = {
            'conservative': {'step': 5, 'max_gain': 500},
            'moderate': {'step': 10, 'max_gain': 1000},
            'aggressive': {'step': 20, 'max_gain': 2000}
        }
        
        step_size = factors[aggressiveness]['step']
        max_gain = factors[aggressiveness]['max_gain']
        
        best_params = PIDParameters()
        best_score = float('inf')
        
        # Set operation mode to speed
        self.set_operation_mode(3)
        self.enable_motor()
        
        # Test different P gains
        for kvp0 in range(50, max_gain, step_size):
            # Set gains (start with I=0)
            self.update_speed_pid(kvp0, 0)
            time.sleep(0.5)  # Allow parameters to take effect
            
            # Perform step test
            logger.info(f"Testing Kvp0={kvp0}")
            self.set_target_speed(0)
            time.sleep(1)
            
            # Start data collection
            collection_thread = self.start_data_collection(duration=5.0, sample_rate=60.0)
            
            # Apply step input
            time.sleep(0.5)
            self.set_target_speed(100)  # 100 RPM step
            
            # Wait for collection to complete
            collection_thread.join()
            
            # Analyze response
            metrics = self.analyze_step_response()
            
            if 'overshoot_percent' in metrics and 'settling_time' in metrics:
                # Score based on overshoot and settling time
                overshoot_error = abs(metrics['overshoot_percent'] - target_overshoot)
                settling_penalty = metrics['settling_time'] * 10
                score = overshoot_error + settling_penalty
                
                logger.info(f"Kvp0={kvp0}: Overshoot={metrics['overshoot_percent']:.1f}%, "
                          f"Settling={metrics['settling_time']:.2f}s, Score={score:.2f}")
                
                if score < best_score:
                    best_score = score
                    best_params.kvp0 = kvp0
                
                # Stop if overshoot is too high
                if metrics['overshoot_percent'] > target_overshoot * 2:
                    logger.info("Overshoot too high, stopping P gain search")
                    break
            
            self.set_target_speed(0)  # Return to zero
            time.sleep(1)
        
        # Now tune I gain
        logger.info(f"Tuning I gain with best P gain: {best_params.kvp0}")
        
        for kvi0 in range(0, best_params.kvp0 // 2, max(1, step_size // 2)):
            self.update_speed_pid(best_params.kvp0, kvi0)
            time.sleep(0.5)
            
            # Test steady-state error
            logger.info(f"Testing Kvi0={kvi0}")
            self.set_target_speed(0)
            time.sleep(1)
            
            collection_thread = self.start_data_collection(duration=8.0, sample_rate=60.0)
            time.sleep(0.5)
            self.set_target_speed(100)
            collection_thread.join()
            
            metrics = self.analyze_step_response()
            
            if 'steady_state_error' in metrics:
                logger.info(f"Kvi0={kvi0}: SS Error={metrics['steady_state_error']:.2f}")
                
                # Check if steady-state error is acceptable
                if metrics['steady_state_error'] < 2.0:  # Less than 2 RPM error
                    best_params.kvi0 = kvi0
                    break
            
            self.set_target_speed(0)
            time.sleep(1)
        
        # Apply final parameters
        self.update_speed_pid(best_params.kvp0, best_params.kvi0)
        self.set_target_speed(0)
        
        logger.info(f"Auto-tune complete: Kvp0={best_params.kvp0}, Kvi0={best_params.kvi0}")
        return best_params
    
    def save_parameters(self) -> bool:
        """Save parameters to controller memory"""
        logger.info("Saving parameters to controller memory...")
        return self.can.write_object('save_parameters', 1)
    
    def plot_response(self, save_path: Optional[str] = None):
        """Plot the collected response data"""
        if len(self.data_buffer['time']) == 0:
            logger.warning("No data to plot")
            return
        
        try:
            # Convert data to numpy arrays safely
            time_data = np.array(self.data_buffer['time'], dtype=np.float64)
            target_data = np.array(self.data_buffer['target'], dtype=np.float64)
            actual_data = np.array(self.data_buffer['actual'], dtype=np.float64)
            error_data = np.array(self.data_buffer['error'], dtype=np.float64)
            current_data = np.array(self.data_buffer['current'], dtype=np.float64)
            
            # Check for valid data
            if len(time_data) == 0:
                logger.warning("No valid data to plot")
                return
            
            fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
            
            # Response plot
            ax1.plot(time_data, target_data, 'r-', label='Target', linewidth=2)
            ax1.plot(time_data, actual_data, 'b-', label='Actual', linewidth=2)
            ax1.set_xlabel('Time (s)')
            ax1.set_ylabel('Speed (RPM)')
            ax1.set_title('Speed Response')
            ax1.legend()
            ax1.grid(True, alpha=0.3)
            
            # Error and current plot
            ax2_twin = ax2.twinx()
            ax2.plot(time_data, error_data, 'orange', label='Following Error', linewidth=2)
            ax2_twin.plot(time_data, current_data, 'purple', label='Current (A)', linewidth=2)
            
            ax2.set_xlabel('Time (s)')
            ax2.set_ylabel('Error', color='orange')
            ax2_twin.set_ylabel('Current (A)', color='purple')
            ax2.set_title('Error and Current')
            ax2.grid(True, alpha=0.3)
            
            # Legends
            lines1, labels1 = ax2.get_legend_handles_labels()
            lines2, labels2 = ax2_twin.get_legend_handles_labels()
            ax2.legend(lines1 + lines2, labels1 + labels2, loc='upper right')
            
            plt.tight_layout()
            
            if save_path:
                plt.savefig(save_path, dpi=300, bbox_inches='tight')
                logger.info(f"Plot saved to {save_path}")
            
            plt.show()
            
        except Exception as e:
            logger.error(f"Error plotting data: {e}")
            print(f"Plot error: {e}")

def main():
    """Main function with command line interface"""
    parser = argparse.ArgumentParser(description='L2DB CAN Bus PID Tuner')
    parser.add_argument('--interface', default='socketcan', 
                       help='CAN interface type (default: socketcan)')
    parser.add_argument('--channel', default='can0', 
                       help='CAN channel (default: can0)')
    parser.add_argument('--node_id', type=int, default=1, 
                       help='Motor node ID (default: 1)')
    parser.add_argument('--baudrate', type=int, default=500000,
                       choices=[500000, 1000000],
                       help='CAN baudrate (default: 500000)')
    parser.add_argument('--auto_tune', action='store_true',
                       help='Perform automatic PID tuning')
    parser.add_argument('--test_duration', type=float, default=10.0,
                       help='Test duration in seconds (default: 10.0)')
    parser.add_argument('--target_speed', type=int, default=100,
                       help='Target speed for testing (default: 100 RPM)')
    parser.add_argument('--save_plot', type=str,
                       help='Save plot to file')
    parser.add_argument('--config', type=str,
                       help='Load configuration from JSON file')
    
    args = parser.parse_args()
    
    # Load configuration if provided
    config = {}
    if args.config and Path(args.config).exists():
        with open(args.config, 'r') as f:
            config = json.load(f)
        logger.info(f"Loaded configuration from {args.config}")
    
    try:
        # Initialize CAN interface
        can_interface = L2DBCANInterface(
            interface=args.interface,
            channel=args.channel,
            node_id=args.node_id,
            baudrate=args.baudrate
        )
        
        # Create PID tuner
        tuner = PIDTuner(can_interface)
        
        # Test connection
        if not can_interface.test_connection():
            logger.error("Failed to establish communication with controller")
            print("ERROR: Cannot communicate with controller. Check:")
            print("1. CAN interface is connected and configured")
            print("2. Controller is powered on")
            print("3. Node ID matches controller setting")
            print("4. CAN baudrate is correct")
            return
        
        # Apply configuration if loaded
        if config:
            if 'pid_parameters' in config:
                params = config['pid_parameters']
                tuner.update_speed_pid(
                    params.get('kvp0', 100),
                    params.get('kvi0', 50)
                )
                tuner.update_position_pid(
                    params.get('kpp0', 200),
                    params.get('feedforward', 0)
                )
        
        # Interactive menu
        while True:
            print("\n=== L2DB PID Tuner Menu ===")
            print("1. Motor Status")
            print("2. Enable Motor")
            print("3. Disable Motor")
            print("4. Set Speed Mode")
            print("5. Manual Speed Test")
            print("6. Update Speed PID")
            print("7. Auto-tune Speed Loop")
            print("8. Plot Last Response")
            print("9. Save Parameters")
            print("0. Exit")
            
            choice = input("\nEnter choice: ").strip()
            
            if choice == '1':
                # Motor status
                status = tuner.get_status()
                print("\n--- Motor Status ---")
                for key, value in status.items():
                    print(f"{key}: {value}")
            
            elif choice == '2':
                # Enable motor
                tuner.enable_motor()
            
            elif choice == '3':
                # Disable motor
                tuner.disable_motor()
            
            elif choice == '4':
                # Set speed mode
                tuner.set_operation_mode(3)
            
            elif choice == '5':
                # Manual speed test
                try:
                    target_speed = int(input("Enter target speed (RPM): "))
                    duration = float(input("Enter test duration (s): ") or "5")
                    
                    print(f"Starting speed test: {target_speed} RPM for {duration}s")
                    
                    # Start data collection
                    collection_thread = tuner.start_data_collection(
                        duration=duration + 6, sample_rate=60.0
                    )
                    
                    # Apply step input
                    tuner.set_target_speed(0)
                    time.sleep(1)
                    tuner.set_target_speed(target_speed)
                    
                    # Wait for test completion
                    time.sleep(duration)
                    tuner.set_target_speed(0)
                    
                    collection_thread.join()
                    
                    # Analyze results
                    metrics = tuner.analyze_step_response()
                    if metrics:
                        print("\n--- Test Results ---")
                        for key, value in metrics.items():
                            print(f"{key}: {value:.3f}")
                    
                except ValueError as e:
                    print(f"Invalid input: {e}")
            
            elif choice == '6':
                # Update speed PID
                try:
                    current_status = tuner.get_status()
                    print(f"\nCurrent status: {current_status}")
                    
                    kvp0 = int(input("Enter Kvp0 (P gain): ") or "100")
                    kvi0 = int(input("Enter Kvi0 (I gain): ") or "50")
                    
                    success = tuner.update_speed_pid(kvp0, kvi0)
                    print(f"PID update: {'Success' if success else 'Failed'}")
                    
                except ValueError as e:
                    print(f"Invalid input: {e}")
            
            elif choice == '7':
                # Auto-tune speed loop
                try:
                    print("\nAuto-tuning options:")
                    print("1. Conservative")
                    print("2. Moderate")
                    print("3. Aggressive")
                    
                    tune_choice = input("Select aggressiveness (1-3): ").strip()
                    aggressiveness_map = {'1': 'conservative', '2': 'moderate', '3': 'aggressive'}
                    aggressiveness = aggressiveness_map.get(tune_choice, 'moderate')
                    
                    target_overshoot = float(input("Target overshoot % (default 10): ") or "10")
                    
                    print(f"\nStarting auto-tune ({aggressiveness}, {target_overshoot}% overshoot)")
                    print("This may take several minutes...")
                    
                    best_params = tuner.auto_tune_speed_loop(
                        target_overshoot=target_overshoot,
                        aggressiveness=aggressiveness
                    )
                    
                    print(f"\nAuto-tune Results:")
                    print(f"Kvp0 (P gain): {best_params.kvp0}")
                    print(f"Kvi0 (I gain): {best_params.kvi0}")
                    
                    save_choice = input("\nSave parameters to controller? (y/n): ").strip().lower()
                    if save_choice == 'y':
                        if tuner.save_parameters():
                            print("Parameters saved successfully")
                        else:
                            print("Failed to save parameters")
                    
                    # Save configuration to file
                    config_data = {
                        'pid_parameters': {
                            'kvp0': best_params.kvp0,
                            'kvi0': best_params.kvi0,
                            'kpp0': best_params.kpp0,
                            'feedforward': best_params.feedforward
                        },
                        'auto_tune_settings': {
                            'aggressiveness': aggressiveness,
                            'target_overshoot': target_overshoot
                        }
                    }
                    
                    config_file = f"pid_config_node{args.node_id}.json"
                    with open(config_file, 'w') as f:
                        json.dump(config_data, f, indent=2)
                    print(f"Configuration saved to {config_file}")
                    
                except ValueError as e:
                    print(f"Invalid input: {e}")
                except KeyboardInterrupt:
                    print("\nAuto-tune interrupted by user")
                    tuner.stop_data_collection()
                    tuner.set_target_speed(0)
            
            elif choice == '8':
                # Plot last response
                # Clean and validate data first
                tuner.clean_data_buffer()
                if not tuner.validate_data_buffer():
                    print("Error: Invalid data in buffer. Cannot plot.")
                    continue
                    
                save_plot = input("Save plot to file? (filename or press enter): ").strip()
                plot_file = save_plot if save_plot else None
                tuner.plot_response(save_path=plot_file)
            
            elif choice == '9':
                # Save parameters
                if tuner.save_parameters():
                    print("Parameters saved to controller memory")
                else:
                    print("Failed to save parameters")
            
            elif choice == '0':
                # Exit
                print("Shutting down...")
                break
            
            else:
                print("Invalid choice")
    
    except KeyboardInterrupt:
        print("\nShutting down...")
    except Exception as e:
        logger.error(f"Unexpected error: {e}")
    finally:
        # Emergency stop and cleanup
        try:
            tuner.set_target_speed(0)
            tuner.disable_motor()
            can_interface.close()
        except:
            pass

def frequency_response_analysis():
    """
    Advanced frequency response analysis function
    Can be called separately for detailed system analysis
    """
    parser = argparse.ArgumentParser(description='L2DB Frequency Response Analysis')
    parser.add_argument('--interface', default='socketcan')
    parser.add_argument('--channel', default='can0')
    parser.add_argument('--node_id', type=int, default=1)
    parser.add_argument('--freq_start', type=float, default=0.1,
                       help='Start frequency in Hz')
    parser.add_argument('--freq_end', type=float, default=10.0,
                       help='End frequency in Hz')
    parser.add_argument('--freq_points', type=int, default=20,
                       help='Number of frequency points')
    parser.add_argument('--amplitude', type=int, default=50,
                       help='Sine wave amplitude in RPM')
    
    args = parser.parse_args()
    
    try:
        # Initialize
        can_interface = L2DBCANInterface(
            interface=args.interface,
            channel=args.channel,
            node_id=args.node_id
        )
        tuner = PIDTuner(can_interface)
        
        # Set up for frequency analysis
        tuner.set_operation_mode(3)  # Speed mode
        tuner.enable_motor()
        
        # Frequency sweep
        frequencies = np.logspace(
            np.log10(args.freq_start), 
            np.log10(args.freq_end), 
            args.freq_points
        )
        
        magnitude_response = []
        phase_response = []
        
        print(f"Starting frequency sweep from {args.freq_start} to {args.freq_end} Hz")
        
        for freq in frequencies:
            print(f"Testing frequency: {freq:.2f} Hz")
            
            # Generate sine wave reference
            duration = max(10.0, 5.0 / freq)  # At least 5 cycles
            sample_rate = 50.0  # Hz
            samples = int(duration * sample_rate)
            
            time_vector = np.linspace(0, duration, samples)
            sine_reference = args.amplitude * np.sin(2 * np.pi * freq * time_vector)
            
            # Collect response data
            tuner.start_data_collection(duration=duration, sample_rate=sample_rate)
            
            # Apply sine wave reference
            start_time = time.time()
            for i, ref_speed in enumerate(sine_reference):
                tuner.set_target_speed(int(ref_speed))
                target_time = start_time + i / sample_rate
                sleep_time = target_time - time.time()
                if sleep_time > 0:
                    time.sleep(sleep_time)
            
            # Reset to zero
            tuner.set_target_speed(0)
            time.sleep(1)
            
            # Analyze response
            if len(tuner.data_buffer['actual']) > samples // 2:
                # Clean data first
                tuner.clean_data_buffer()
                
                # Use second half of data (steady state)
                start_idx = len(tuner.data_buffer['actual']) // 2
                try:
                    actual_data = np.array(tuner.data_buffer['actual'][start_idx:], dtype=np.float64)
                    target_data = np.array(tuner.data_buffer['target'][start_idx:], dtype=np.float64)
                    
                    # Check for valid data
                    if len(actual_data) == 0 or len(target_data) == 0:
                        magnitude_response.append(0)
                        phase_response.append(0)
                        print("  No valid data")
                        continue
                    
                    # Calculate magnitude and phase using FFT
                    target_fft = np.fft.fft(target_data)
                    actual_fft = np.fft.fft(actual_data)
                    
                    # Find dominant frequency component
                    freqs = np.fft.fftfreq(len(target_data), 1/sample_rate)
                    target_freq_idx = np.argmin(np.abs(freqs - freq))
                    
                    if target_freq_idx < len(target_fft) and np.abs(target_fft[target_freq_idx]) > 1e-6:
                        magnitude = np.abs(actual_fft[target_freq_idx]) / np.abs(target_fft[target_freq_idx])
                        phase = np.angle(actual_fft[target_freq_idx]) - np.angle(target_fft[target_freq_idx])
                        phase = np.degrees(phase)
                        
                        magnitude_response.append(float(magnitude))
                        phase_response.append(float(phase))
                        
                        print(f"  Magnitude: {magnitude:.3f}, Phase: {phase:.1f}°")
                    else:
                        magnitude_response.append(0.0)
                        phase_response.append(0.0)
                        print("  No response detected")
                        
                except Exception as e:
                    logger.error(f"Error processing frequency {freq}: {e}")
                    magnitude_response.append(0.0)
                    phase_response.append(0.0)
                    print(f"  Processing error: {e}")
            else:
                magnitude_response.append(0.0)
                phase_response.append(0.0)
                print("  Insufficient data")
        
        # Plot Bode plot
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))
        
        # Magnitude plot
        magnitude_db = 20 * np.log10(np.array(magnitude_response) + 1e-10)
        ax1.semilogx(frequencies, magnitude_db, 'b-o', linewidth=2, markersize=4)
        ax1.set_xlabel('Frequency (Hz)')
        ax1.set_ylabel('Magnitude (dB)')
        ax1.set_title('Frequency Response - Magnitude')
        ax1.grid(True, alpha=0.3)
        
        # Phase plot
        ax2.semilogx(frequencies, phase_response, 'r-o', linewidth=2, markersize=4)
        ax2.set_xlabel('Frequency (Hz)')
        ax2.set_ylabel('Phase (degrees)')
        ax2.set_title('Frequency Response - Phase')
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        # Save results
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        plot_file = f"bode_plot_node{args.node_id}_{timestamp}.png"
        plt.savefig(plot_file, dpi=300, bbox_inches='tight')
        print(f"Bode plot saved to {plot_file}")
        
        # Save data
        data_file = f"frequency_response_node{args.node_id}_{timestamp}.json"
        results = {
            'frequencies': frequencies.tolist(),
            'magnitude': magnitude_response,
            'phase': phase_response,
            'magnitude_db': magnitude_db.tolist(),
            'test_parameters': {
                'freq_start': args.freq_start,
                'freq_end': args.freq_end,
                'amplitude': args.amplitude,
                'node_id': args.node_id
            }
        }
        
        with open(data_file, 'w') as f:
            json.dump(results, f, indent=2)
        print(f"Results saved to {data_file}")
        
        plt.show()
        
    except Exception as e:
        logger.error(f"Frequency analysis error: {e}")
    finally:
        try:
            tuner.set_target_speed(0)
            tuner.disable_motor()
            can_interface.close()
        except:
            pass

if __name__ == "__main__":
    # Check if frequency analysis is requested
    if len(sys.argv) > 1 and sys.argv[1] == 'frequency':
        import sys
        sys.argv.pop(1)  # Remove 'frequency' argument
        frequency_response_analysis()
    else:
        main()