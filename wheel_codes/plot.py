#!/usr/bin/env python3
"""
PID Control Real-time Plotter
Standalone plotting utility for monitoring L2DB motor PID performance
"""

import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np
import time
import threading
from collections import deque
from l2db_motor_driver import L2DBMotorDriver


class PIDPlotter:
    """Real-time PID performance plotter"""
    
    def __init__(self, motor1_id=1, motor2_id=2, interface='socketcan', channel='can0'):
        """
        Initialize PID plotter
        
        Args:
            motor1_id: First motor node ID
            motor2_id: Second motor node ID  
            interface: CAN interface type
            channel: CAN channel
        """
        self.motor1 = L2DBMotorDriver(interface, channel, motor1_id)
        self.motor2 = L2DBMotorDriver(interface, channel, motor2_id)
        
        self.running = False
        self.fig = None
        self.axes = None
        self.animation = None
        
        # Plot settings
        self.update_interval = 100  # ms
        self.time_window = 30  # seconds to display
        
        print(f"PID Plotter initialized for motors {motor1_id} and {motor2_id}")
    
    def start_monitoring(self):
        """Start real-time monitoring and plotting"""
        if self.running:
            print("Monitoring already running")
            return
        
        print("Starting PID monitoring...")
        
        # Enable data logging
        self.motor1.enable_data_logging()
        self.motor2.enable_data_logging()
        
        self.running = True
        
        # Set up matplotlib
        plt.ion()
        self.setup_plots()
        
        # Start animation
        self.animation = animation.FuncAnimation(
            self.fig, 
            self.update_plots, 
            interval=self.update_interval,
            cache_frame_data=False
        )
        
        plt.show()
        print("Real-time monitoring started. Close the plot window to stop.")
        
        # Keep running until plot is closed
        try:
            while self.running and plt.get_fignums():
                plt.pause(0.1)
        except KeyboardInterrupt:
            print("\nMonitoring interrupted by user")
        finally:
            self.stop_monitoring()
    
    def stop_monitoring(self):
        """Stop monitoring"""
        if not self.running:
            return
        
        print("Stopping PID monitoring...")
        self.running = False
        
        # Disable data logging
        self.motor1.disable_data_logging()
        self.motor2.disable_data_logging()
        
        if self.animation:
            self.animation.event_source.stop()
        
        if self.fig:
            plt.close(self.fig)
        
        plt.ioff()
        print("Monitoring stopped")
    
    def setup_plots(self):
        """Set up the plot layout"""
        self.fig, self.axes = plt.subplots(2, 3, figsize=(18, 10))
        self.fig.suptitle('Real-time PID Control Analysis', fontsize=16, fontweight='bold')
        
        # Configure individual subplots
        subplot_configs = [
            ('RPM Tracking', 'Time (s)', 'RPM', (0, 0)),
            ('Tracking Error', 'Time (s)', 'Error (RPM)', (0, 1)),
            ('PID Output', 'Time (s)', 'PID Output', (0, 2)),
            ('Motor Current', 'Time (s)', 'Current (A)', (1, 0)),
            ('Error Distribution', 'Error (RPM)', 'Frequency', (1, 1)),
            ('Performance Metrics', '', '', (1, 2))
        ]
        
        for title, xlabel, ylabel, (row, col) in subplot_configs:
            ax = self.axes[row, col]
            ax.set_title(title, fontweight='bold')
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            ax.grid(True, alpha=0.3)
        
        plt.tight_layout()
    
    def update_plots(self, frame):
        """Update all plots with current data"""
        if not self.running:
            return
        
        # Get data from both motors
        data1 = self.motor1.get_plot_data()
        data2 = self.motor2.get_plot_data()
        
        if not data1['time'] and not data2['time']:
            return
        
        # Clear all axes
        for ax in self.axes.flat:
            ax.clear()
        
        # Reconfigure axes after clearing
        self.setup_plot_axes()
        
        # Process and plot data
        self.plot_rpm_tracking(data1, data2)
        self.plot_tracking_error(data1, data2)
        self.plot_pid_output(data1, data2)
        self.plot_motor_current(data1, data2)
        self.plot_error_distribution(data1, data2)
        self.plot_performance_metrics(data1, data2)
        
        plt.tight_layout()
    
    def setup_plot_axes(self):
        """Setup axes after clearing"""
    def setup_plot_axes(self):
        """Setup axes after clearing"""
        titles = [
            'RPM Tracking', 'Tracking Error', 'PID Output',
            'Motor Current', 'Error Distribution', 'Performance Metrics'
        ]
        
        xlabels = [
            'Time (s)', 'Time (s)', 'Time (s)',
            'Time (s)', 'Error (RPM)', ''
        ]
        
        ylabels = [
            'RPM', 'Error (RPM)', 'PID Output',
            'Current (A)', 'Frequency', ''
        ]
        
        for i, (ax, title, xlabel, ylabel) in enumerate(zip(self.axes.flat, titles, xlabels, ylabels)):
            ax.set_title(title, fontweight='bold')
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            if i < 5:  # Don't add grid to performance metrics plot
                ax.grid(True, alpha=0.3)
    
    def get_time_filtered_data(self, data):
        """Filter data to show only recent time window"""
        if not data['time']:
            return data
        
        current_time = time.time()
        cutoff_time = current_time - self.time_window
        
        # Find start index for time window
        start_idx = 0
        for i, t in enumerate(data['time']):
            if t >= cutoff_time:
                start_idx = i
                break
        
        # Filter all data arrays
        filtered_data = {}
        for key, values in data.items():
            if values:
                filtered_data[key] = values[start_idx:]
            else:
                filtered_data[key] = []
        
        return filtered_data
    
    def plot_rpm_tracking(self, data1, data2):
        """Plot RPM tracking for both motors"""
        ax = self.axes[0, 0]
        
        # Filter data for time window
        data1_filtered = self.get_time_filtered_data(data1)
        data2_filtered = self.get_time_filtered_data(data2)
        
        # Convert to relative time
        if data1_filtered['time']:
            start_time = data1_filtered['time'][0]
            rel_time1 = [(t - start_time) for t in data1_filtered['time']]
            
            if data1_filtered['target_rpm'] and data1_filtered['actual_rpm']:
                ax.plot(rel_time1, data1_filtered['target_rpm'], 'r--', label='Motor 1 Target', linewidth=2, alpha=0.8)
                ax.plot(rel_time1, data1_filtered['actual_rpm'], 'r-', label='Motor 1 Actual', linewidth=2)
        
        if data2_filtered['time']:
            start_time = data2_filtered['time'][0] if data2_filtered['time'] else data1_filtered['time'][0]
            rel_time2 = [(t - start_time) for t in data2_filtered['time']]
            
            if data2_filtered['target_rpm'] and data2_filtered['actual_rpm']:
                ax.plot(rel_time2, data2_filtered['target_rpm'], 'b--', label='Motor 2 Target', linewidth=2, alpha=0.8)
                ax.plot(rel_time2, data2_filtered['actual_rpm'], 'b-', label='Motor 2 Actual', linewidth=2)
        
        ax.legend()
        ax.set_ylim(-150, 150)  # Reasonable RPM range
    
    def plot_tracking_error(self, data1, data2):
        """Plot tracking error for both motors"""
        ax = self.axes[0, 1]
        
        data1_filtered = self.get_time_filtered_data(data1)
        data2_filtered = self.get_time_filtered_data(data2)
        
        if data1_filtered['time'] and data1_filtered['error']:
            start_time = data1_filtered['time'][0]
            rel_time1 = [(t - start_time) for t in data1_filtered['time']]
            ax.plot(rel_time1, data1_filtered['error'], 'r-', label='Motor 1 Error', linewidth=2)
        
        if data2_filtered['time'] and data2_filtered['error']:
            start_time = data2_filtered['time'][0] if data2_filtered['time'] else data1_filtered['time'][0]
            rel_time2 = [(t - start_time) for t in data2_filtered['time']]
            ax.plot(rel_time2, data2_filtered['error'], 'b-', label='Motor 2 Error', linewidth=2)
        
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        ax.legend()
    
    def plot_pid_output(self, data1, data2):
        """Plot PID controller output"""
        ax = self.axes[0, 2]
        
        data1_filtered = self.get_time_filtered_data(data1)
        data2_filtered = self.get_time_filtered_data(data2)
        
        if data1_filtered['time'] and data1_filtered['pid_output']:
            start_time = data1_filtered['time'][0]
            rel_time1 = [(t - start_time) for t in data1_filtered['time']]
            ax.plot(rel_time1, data1_filtered['pid_output'], 'r-', label='Motor 1 Output', linewidth=2)
        
        if data2_filtered['time'] and data2_filtered['pid_output']:
            start_time = data2_filtered['time'][0] if data2_filtered['time'] else data1_filtered['time'][0]
            rel_time2 = [(t - start_time) for t in data2_filtered['time']]
            ax.plot(rel_time2, data2_filtered['pid_output'], 'b-', label='Motor 2 Output', linewidth=2)
        
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        ax.legend()
    
    def plot_motor_current(self, data1, data2):
        """Plot motor current consumption"""
        ax = self.axes[1, 0]
        
        data1_filtered = self.get_time_filtered_data(data1)
        data2_filtered = self.get_time_filtered_data(data2)
        
        if data1_filtered['time'] and data1_filtered['current']:
            start_time = data1_filtered['time'][0]
            rel_time1 = [(t - start_time) for t in data1_filtered['time']]
            ax.plot(rel_time1, data1_filtered['current'], 'r-', label='Motor 1 Current', linewidth=2)
        
        if data2_filtered['time'] and data2_filtered['current']:
            start_time = data2_filtered['time'][0] if data2_filtered['time'] else data1_filtered['time'][0]
            rel_time2 = [(t - start_time) for t in data2_filtered['time']]
            ax.plot(rel_time2, data2_filtered['current'], 'b-', label='Motor 2 Current', linewidth=2)
        
        ax.legend()
        ax.set_ylim(0, 10)  # Reasonable current range
    
    def plot_error_distribution(self, data1, data2):
        """Plot histogram of tracking errors"""
        ax = self.axes[1, 1]
        
        errors1 = data1['error'] if data1['error'] else []
        errors2 = data2['error'] if data2['error'] else []
        
        if errors1:
            ax.hist(errors1, bins=30, alpha=0.7, color='red', label='Motor 1', density=True)
        
        if errors2:
            ax.hist(errors2, bins=30, alpha=0.7, color='blue', label='Motor 2', density=True)
        
        ax.axvline(x=0, color='k', linestyle='--', alpha=0.5)
        ax.legend()
        ax.set_xlim(-50, 50)  # Reasonable error range
    
    def plot_performance_metrics(self, data1, data2):
        """Plot key performance metrics"""
        ax = self.axes[1, 2]
        ax.axis('off')  # Turn off axes for text display
        
        # Calculate metrics
        metrics_text = "Performance Metrics\n" + "="*25 + "\n\n"
        
        # Motor 1 metrics
        if data1['error']:
            rmse1 = np.sqrt(np.mean(np.array(data1['error'])**2))
            mae1 = np.mean(np.abs(data1['error']))
            max_error1 = max(data1['error'], key=abs)
            
            metrics_text += f"Motor 1:\n"
            metrics_text += f"  RMSE: {rmse1:.2f} RPM\n"
            metrics_text += f"  MAE:  {mae1:.2f} RPM\n"
            metrics_text += f"  Max Error: {max_error1:.2f} RPM\n"
            
            if data1['current']:
                avg_current1 = np.mean(data1['current'])
                metrics_text += f"  Avg Current: {avg_current1:.2f} A\n"
        
        metrics_text += "\n"
        
        # Motor 2 metrics  
        if data2['error']:
            rmse2 = np.sqrt(np.mean(np.array(data2['error'])**2))
            mae2 = np.mean(np.abs(data2['error']))
            max_error2 = max(data2['error'], key=abs)
            
            metrics_text += f"Motor 2:\n"
            metrics_text += f"  RMSE: {rmse2:.2f} RPM\n"
            metrics_text += f"  MAE:  {mae2:.2f} RPM\n"
            metrics_text += f"  Max Error: {max_error2:.2f} RPM\n"
            
            if data2['current']:
                avg_current2 = np.mean(data2['current'])
                metrics_text += f"  Avg Current: {avg_current2:.2f} A\n"
        
        # PID gains
        metrics_text += f"\nPID Gains:\n"
        metrics_text += f"  Kp: {self.motor1.kp:.2f}\n"
        metrics_text += f"  Ki: {self.motor1.ki:.2f}\n"
        metrics_text += f"  Kd: {self.motor1.kd:.2f}\n"
        
        # Display time window info
        metrics_text += f"\nTime Window: {self.time_window}s\n"
        metrics_text += f"Update Rate: {1000/self.update_interval:.1f} Hz"
        
        ax.text(0.05, 0.95, metrics_text, transform=ax.transAxes, fontsize=10,
                verticalalignment='top', fontfamily='monospace',
                bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.8))
    
    def save_data_to_csv(self, filename=None):
        """Save current data to CSV file"""
        if filename is None:
            timestamp = time.strftime("%Y%m%d_%H%M%S")
            filename = f"pid_data_{timestamp}.csv"
        
        data1 = self.motor1.get_plot_data()
        data2 = self.motor2.get_plot_data()
        
        import csv
        
        with open(filename, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            
            # Write header
            writer.writerow([
                'Time', 'Motor1_Target_RPM', 'Motor1_Actual_RPM', 'Motor1_Error',
                'Motor1_PID_Output', 'Motor1_Current', 'Motor2_Target_RPM',
                'Motor2_Actual_RPM', 'Motor2_Error', 'Motor2_PID_Output', 'Motor2_Current'
            ])
            
            # Write data
            max_len = max(len(data1['time']), len(data2['time']))
            
            for i in range(max_len):
                row = []
                
                # Time (use motor1 time or motor2 time if available)
                if i < len(data1['time']):
                    row.append(data1['time'][i])
                elif i < len(data2['time']):
                    row.append(data2['time'][i])
                else:
                    row.append('')
                
                # Motor 1 data
                for key in ['target_rpm', 'actual_rpm', 'error', 'pid_output', 'current']:
                    if i < len(data1[key]):
                        row.append(data1[key][i])
                    else:
                        row.append('')
                
                # Motor 2 data
                for key in ['target_rpm', 'actual_rpm', 'error', 'pid_output', 'current']:
                    if i < len(data2[key]):
                        row.append(data2[key][i])
                    else:
                        row.append('')
                
                writer.writerow(row)
        
        print(f"Data saved to {filename}")
    
    def close(self):
        """Clean up resources"""
        self.stop_monitoring()
        L2DBMotorDriver.close_bus()


def main():
    """Main function for standalone plotting"""
    import argparse
    
    parser = argparse.ArgumentParser(description='Real-time PID Control Plotter for L2DB Motors')
    parser.add_argument('--motor1-id', type=int, default=1, help='Motor 1 CAN ID (default: 1)')
    parser.add_argument('--motor2-id', type=int, default=2, help='Motor 2 CAN ID (default: 2)')
    parser.add_argument('--interface', default='socketcan', help='CAN interface type (default: socketcan)')
    parser.add_argument('--channel', default='can0', help='CAN channel (default: can0)')
    parser.add_argument('--time-window', type=int, default=30, help='Time window in seconds (default: 30)')
    parser.add_argument('--update-rate', type=int, default=10, help='Update rate in Hz (default: 10)')
    parser.add_argument('--save-data', action='store_true', help='Save data to CSV when done')
    
    args = parser.parse_args()
    
    try:
        # Create plotter
        plotter = PIDPlotter(
            motor1_id=args.motor1_id,
            motor2_id=args.motor2_id,
            interface=args.interface,
            channel=args.channel
        )
        
        # Configure settings
        plotter.time_window = args.time_window
        plotter.update_interval = 1000 // args.update_rate
        
        print(f"Starting PID plotter...")
        print(f"Motor IDs: {args.motor1_id}, {args.motor2_id}")
        print(f"CAN: {args.interface} on {args.channel}")
        print(f"Time window: {args.time_window}s")
        print(f"Update rate: {args.update_rate} Hz")
        print("Press Ctrl+C to stop")
        
        # Start monitoring
        plotter.start_monitoring()
        
        # Save data if requested
        if args.save_data:
            plotter.save_data_to_csv()
    
    except KeyboardInterrupt:
        print("\nStopping plotter...")
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if 'plotter' in locals():
            plotter.close()


if __name__ == "__main__":
    main()