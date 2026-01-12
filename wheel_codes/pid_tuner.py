#!/usr/bin/env python3
"""
PID Tuning Guide and Auto-Tuner for L2DB Motors
Provides automated PID tuning and tuning guidance
"""

import numpy as np
import time
import matplotlib.pyplot as plt
from l2db_motor_driver import L2DBMotorDriver


class PIDTuner:
    """Automated PID tuning utility"""
    
    def __init__(self, motor_driver):
        """
        Initialize PID tuner
        
        Args:
            motor_driver: L2DBMotorDriver instance
        """
        self.motor = motor_driver
        self.test_results = []
        
    def step_response_test(self, target_rpm=50, duration=10, settle_time=2):
        """
        Perform step response test
        
        Args:
            target_rpm: Target RPM for step input
            duration: Test duration in seconds
            settle_time: Initial settling time in seconds
            
        Returns:
            dict: Test results with time, target, actual, and error data
        """
        print(f"Starting step response test: {target_rpm} RPM for {duration}s")
        
        # Clear previous data
        self.motor.clear_data_log()
        self.motor.enable_data_logging()
        
        # Start with zero speed
        self.motor.set_target_velocity_rpm(0)
        time.sleep(settle_time)
        
        # Clear data after settling
        self.motor.clear_data_log()
        
        # Apply step input
        start_time = time.time()
        self.motor.set_target_velocity_rpm(target_rpm)
        
        # Collect data
        while time.time() - start_time < duration:
            time.sleep(0.1)
        
        # Stop motor
        self.motor.set_target_velocity_rpm(0)
        
        # Get collected data
        data = self.motor.get_plot_data()
        self.motor.disable_data_logging()
        
        return self.analyze_step_response(data, target_rpm)
    
    def analyze_step_response(self, data, target_rpm):
        """
        Analyze step response characteristics
        
        Args:
            data: Plot data from motor
            target_rpm: Target RPM that was commanded
            
        Returns:
            dict: Analysis results
        """
        if not data['time'] or not data['actual_rpm']:
            return None
        
        actual_rpm = np.array(data['actual_rpm'])
        time_array = np.array(data['time'])
        
        # Convert to relative time
        time_rel = time_array - time_array[0]
        
        # Find steady-state value (last 20% of data)
        steady_start = int(0.8 * len(actual_rpm))
        steady_state = np.mean(actual_rpm[steady_start:])
        
        # Calculate steady-state error
        ss_error = abs(target_rpm - steady_state)
        
        # Find rise time (10% to 90% of final value)
        final_value = steady_state
        ten_percent = 0.1 * final_value
        ninety_percent = 0.9 * final_value
        
        rise_start_idx = np.where(actual_rpm >= ten_percent)[0]
        rise_end_idx = np.where(actual_rpm >= ninety_percent)[0]
        
        rise_time = None
        if len(rise_start_idx) > 0 and len(rise_end_idx) > 0:
            rise_time = time_rel[rise_end_idx[0]] - time_rel[rise_start_idx[0]]
        
        # Find overshoot
        max_value = np.max(actual_rpm)
        overshoot_percent = ((max_value - final_value) / final_value) * 100 if final_value != 0 else 0
        
        # Find settling time (within 5% of final value)
        tolerance = 0.05 * abs(final_value)
        settled_indices = np.where(np.abs(actual_rpm - final_value) <= tolerance)[0]
        
        settling_time = None
        if len(settled_indices) > 0:
            # Find first index where it stays within tolerance
            for i in range(len(settled_indices) - 10):
                if all(np.abs(actual_rpm[settled_indices[i]:settled_indices[i]+10] - final_value) <= tolerance):
                    settling_time = time_rel[settled_indices[i]]
                    break
        
        # Calculate performance metrics
        rmse = np.sqrt(np.mean((actual_rpm - target_rpm)**2))
        
        results = {
            'target_rpm': target_rpm,
            'steady_state_value': steady_state,
            'steady_state_error': ss_error,
            'rise_time': rise_time,
            'settling_time': settling_time,
            'overshoot_percent': overshoot_percent,
            'max_value': max_value,
            'rmse': rmse,
            'time_data': time_rel,
            'rpm_data': actual_rpm
        }
        
        return results
    
    def ziegler_nichols_tuning(self, test_results):
        """
        Apply Ziegler-Nichols tuning rules
        
        Args:
            test_results: Results from step_response_test
            
        Returns:
            dict: Suggested PID gains
        """
        if not test_results:
            return None
        
        # Extract key parameters
        rise_time = test_results.get('rise_time', 1.0)
        settling_time = test_results.get('settling_time', 5.0)
        overshoot = test_results.get('overshoot_percent', 0)
        
        # Estimate system parameters
        # For a first-order system approximation
        if rise_time and settling_time:
            # Time constant estimation
            tau = settling_time / 4  # Rough approximation
            
            # Delay time estimation
            delay = rise_time * 0.1  # Rough approximation
            
            if delay > 0:
                # Ziegler-Nichols PID tuning for step response
                kp = 1.2 / delay
                ki = kp / (2 * delay)
                kd = kp * delay / 2
            else:
                # Fallback values
                kp = 1.0 / rise_time if rise_time > 0 else 1.0
                ki = kp / 5.0
                kd = kp * 0.1
        else:
            # Default conservative values
            kp = 1.0
            ki = 0.1
            kd = 0.05
        
        # Adjust based on overshoot
        if overshoot > 20:
            kp *= 0.8  # Reduce proportional gain
            kd *= 1.2  # Increase derivative gain
        elif overshoot < 5:
            kp *= 1.2  # Increase proportional gain
        
        return {
            'kp': max(0.1, min(10.0, kp)),  # Clamp values
            'ki': max(0.01, min(2.0, ki)),
            'kd': max(0.0, min(1.0, kd))
        }
    
    def cohen_coon_tuning(self, test_results):
        """
        Apply Cohen-Coon tuning method
        
        Args:
            test_results: Results from step_response_test
            
        Returns:
            dict: Suggested PID gains
        """
        if not test_results:
            return None
        
        rise_time = test_results.get('rise_time', 1.0)
        settling_time = test_results.get('settling_time', 5.0)
        
        if rise_time and settling_time:
            # Estimate delay and time constant
            delay = rise_time * 0.15  # Approximation
            tau = settling_time / 3   # Approximation
            
            if delay > 0 and tau > 0:
                ratio = delay / tau
                
                # Cohen-Coon tuning formulas
                kp = (1.35 / delay) * (1 + 0.18 * ratio)
                ki = kp * (2.5 - 2 * ratio) / (1 + 0.39 * ratio)
                kd = kp * delay * (0.37 - 0.37 * ratio) / (1 + 0.81 * ratio)
            else:
                # Fallback
                kp, ki, kd = 1.0, 0.2, 0.1
        else:
            kp, ki, kd = 1.0, 0.2, 0.1
        
        return {
            'kp': max(0.1, min(10.0, kp)),
            'ki': max(0.01, min(2.0, ki)),
            'kd': max(0.0, min(1.0, kd))
        }
    
    def auto_tune(self, target_rpm_list=[25, 50, 75], methods=['ziegler_nichols', 'cohen_coon']):
        """
        Perform automatic tuning with multiple test points
        
        Args:
            target_rpm_list: List of RPM values to test
            methods: Tuning methods to try
            
        Returns:
            dict: Best tuning parameters and test results
        """
        print("Starting automatic PID tuning...")
        
        all_results = []
        all_gains = {method: [] for method in methods}
        
        # Test multiple operating points
        for target_rpm in target_rpm_list:
            print(f"\nTesting at {target_rpm} RPM...")
            
            # Perform step response test
            results = self.step_response_test(target_rpm, duration=8, settle_time=2)
            if results:
                all_results.append(results)
                
                # Try different tuning methods
                for method in methods:
                    if method == 'ziegler_nichols':
                        gains = self.ziegler_nichols_tuning(results)
                    elif method == 'cohen_coon':
                        gains = self.cohen_coon_tuning(results)
                    else:
                        continue
                    
                    if gains:
                        all_gains[method].append(gains)
                        print(f"{method}: Kp={gains['kp']:.3f}, Ki={gains['ki']:.3f}, Kd={gains['kd']:.3f}")
        
        # Average the gains from different test points
        final_gains = {}
        for method in methods:
            if all_gains[method]:
                avg_kp = np.mean([g['kp'] for g in all_gains[method]])
                avg_ki = np.mean([g['ki'] for g in all_gains[method]])
                avg_kd = np.mean([g['kd'] for g in all_gains[method]])
                
                final_gains[method] = {
                    'kp': avg_kp,
                    'ki': avg_ki,
                    'kd': avg_kd
                }
        
        return {
            'test_results': all_results,
            'suggested_gains': final_gains,
            'recommended_method': 'ziegler_nichols'  # Default recommendation
        }
    
    def plot_step_response(self, test_results):
        """Plot step response results"""
        if not test_results:
            print("No test results to plot")
            return
        
        plt.figure(figsize=(12, 8))
        
        # Plot step response
        plt.subplot(2, 1, 1)
        plt.plot(test_results['time_data'], test_results['rpm_data'], 'b-', linewidth=2, label='Actual RPM')
        plt.axhline(y=test_results['target_rpm'], color='r', linestyle='--', linewidth=2, label='Target RPM')
        plt.axhline(y=test_results['steady_state_value'], color='g', linestyle=':', linewidth=1, label='Steady State')
        
        # Mark key points
        if test_results['rise_time']:
            plt.axvline(x=test_results['rise_time'], color='orange', linestyle=':', alpha=0.7, label='Rise Time')
        
        if test_results['settling_time']:
            plt.axvline(x=test_results['settling_time'], color='purple', linestyle=':', alpha=0.7, label='Settling Time')
        
        plt.xlabel('Time (s)')
        plt.ylabel('RPM')
        plt.title('Step Response Analysis')
        plt.grid(True, alpha=0.3)
        plt.legend()
        
        # Plot error
        plt.subplot(2, 1, 2)
        error = test_results['rpm_data'] - test_results['target_rpm']
        plt.plot(test_results['time_data'], error, 'r-', linewidth=2)
        plt.axhline(y=0, color='k', linestyle='--', alpha=0.5)
        plt.xlabel('Time (s)')
        plt.ylabel('Error (RPM)')
        plt.title('Tracking Error')
        plt.grid(True, alpha=0.3)
        
        # Add metrics text
        settling_time_str = f"{test_results['settling_time']:.2f}s" if test_results['settling_time'] else 'N/A'
        rise_time_str = f"{test_results['rise_time']:.2f}s" if test_results['rise_time'] else 'N/A'
        
        metrics_text = f"""Step Response Metrics:
        Rise Time: {rise_time_str}
        Settling Time: {settling_time_str}
        Overshoot: {test_results['overshoot_percent']:.1f}%
        SS Error: {test_results['steady_state_error']:.2f} RPM
        RMSE: {test_results['rmse']:.2f} RPM"""
        
        plt.figtext(0.02, 0.02, metrics_text, fontsize=10, fontfamily='monospace',
                   bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.8))
        
        plt.tight_layout()
        plt.show()


def print_tuning_guide():
    """Print PID tuning guide"""
def print_tuning_guide():
    """Print PID tuning guide"""
    guide = """
    ╔══════════════════════════════════════════════════════════════╗
    ║                    PID TUNING GUIDE                          ║
    ╠══════════════════════════════════════════════════════════════╣
    ║                                                              ║
    ║ Proportional (Kp):                                           ║
    ║   • Reduces steady-state error                               ║
    ║   • Too high: Overshoot and oscillation                     ║
    ║   • Too low: Slow response, large steady-state error        ║
    ║                                                              ║
    ║ Integral (Ki):                                               ║
    ║   • Eliminates steady-state error                            ║
    ║   • Too high: Overshoot and slow settling                   ║
    ║   • Too low: Persistent steady-state error                  ║
    ║                                                              ║
    ║ Derivative (Kd):                                             ║
    ║   • Reduces overshoot and improves stability                ║
    ║   • Too high: Noise amplification and instability           ║
    ║   • Too low: Overshoot and oscillation                      ║
    ║                                                              ║
    ║ Tuning Process:                                              ║
    ║   1. Start with Kp only (Ki=0, Kd=0)                       ║
    ║   2. Increase Kp until oscillation starts                   ║
    ║   3. Add Ki to eliminate steady-state error                 ║
    ║   4. Add Kd to reduce overshoot                             ║
    ║                                                              ║
    ║ Quick Fixes:                                                 ║
    ║   • Too much overshoot: Decrease Kp, increase Kd           ║
    ║   • Too slow: Increase Kp                                   ║
    ║   • Steady-state error: Increase Ki                         ║
    ║   • Oscillation: Decrease Kp and Ki, increase Kd           ║
    ║                                                              ║
    ╚══════════════════════════════════════════════════════════════╝
    """
    print(guide)


def manual_tuning_session(motor):
    """Interactive manual tuning session"""
    print("\n" + "="*60)
    print("MANUAL PID TUNING SESSION")
    print("="*60)
    
    # Get current gains
    current_kp = motor.kp
    current_ki = motor.ki
    current_kd = motor.kd
    
    print(f"Current gains: Kp={current_kp:.3f}, Ki={current_ki:.3f}, Kd={current_kd:.3f}")
    
    while True:
        print("\nCommands:")
        print("  1. Test step response")
        print("  2. Adjust Kp")
        print("  3. Adjust Ki")
        print("  4. Adjust Kd")
        print("  5. Reset gains")
        print("  6. Apply gains to motor")
        print("  7. Show tuning guide")
        print("  q. Quit")
        
        choice = input("\nEnter choice: ").strip().lower()
        
        if choice == '1':
            try:
                rpm = float(input("Enter target RPM (default 50): ") or "50")
                duration = float(input("Enter test duration in seconds (default 8): ") or "8")
                
                tuner = PIDTuner(motor)
                print("\nStarting step response test...")
                results = tuner.step_response_test(rpm, duration)
                
                if results:
                    print(f"\nTest Results:")
                    print(f"  Rise Time: {results['rise_time']:.2f}s" if results['rise_time'] else "  Rise Time: N/A")
                    print(f"  Settling Time: {results['settling_time']:.2f}s" if results['settling_time'] else "  Settling Time: N/A")
                    print(f"  Overshoot: {results['overshoot_percent']:.1f}%")
                    print(f"  Steady-State Error: {results['steady_state_error']:.2f} RPM")
                    print(f"  RMSE: {results['rmse']:.2f} RPM")
                    
                    # Ask if user wants to plot
                    if input("\nPlot results? (y/n): ").strip().lower() == 'y':
                        tuner.plot_step_response(results)
                
            except ValueError:
                print("Invalid input. Please enter numeric values.")
            except Exception as e:
                print(f"Test failed: {e}")
        
        elif choice == '2':
            try:
                new_kp = float(input(f"Current Kp: {current_kp:.3f}. Enter new Kp: "))
                current_kp = max(0.0, new_kp)
                print(f"Kp set to {current_kp:.3f}")
            except ValueError:
                print("Invalid input. Please enter a numeric value.")
        
        elif choice == '3':
            try:
                new_ki = float(input(f"Current Ki: {current_ki:.3f}. Enter new Ki: "))
                current_ki = max(0.0, new_ki)
                print(f"Ki set to {current_ki:.3f}")
            except ValueError:
                print("Invalid input. Please enter a numeric value.")
        
        elif choice == '4':
            try:
                new_kd = float(input(f"Current Kd: {current_kd:.3f}. Enter new Kd: "))
                current_kd = max(0.0, new_kd)
                print(f"Kd set to {current_kd:.3f}")
            except ValueError:
                print("Invalid input. Please enter a numeric value.")
        
        elif choice == '5':
            current_kp = 1.0
            current_ki = 0.1
            current_kd = 0.05
            print("Gains reset to default values")
        
        elif choice == '6':
            motor.set_pid_gains(kp=current_kp, ki=current_ki, kd=current_kd)
            print(f"Gains applied to motor: Kp={current_kp:.3f}, Ki={current_ki:.3f}, Kd={current_kd:.3f}")
        
        elif choice == '7':
            print_tuning_guide()
        
        elif choice == 'q':
            break
        
        else:
            print("Invalid choice. Please try again.")


def compare_tuning_methods(motor, target_rpm=50):
    """Compare different tuning methods"""
    print(f"\nComparing tuning methods at {target_rpm} RPM...")
    
    tuner = PIDTuner(motor)
    
    # Perform step response test
    print("Performing baseline step response test...")
    results = tuner.step_response_test(target_rpm, duration=10)
    
    if not results:
        print("Step response test failed")
        return
    
    # Get tuning suggestions from different methods
    zn_gains = tuner.ziegler_nichols_tuning(results)
    cc_gains = tuner.cohen_coon_tuning(results)
    
    print("\nTuning Method Comparison:")
    print("="*50)
    
    if zn_gains:
        print(f"Ziegler-Nichols Method:")
        print(f"  Kp: {zn_gains['kp']:.3f}")
        print(f"  Ki: {zn_gains['ki']:.3f}")
        print(f"  Kd: {zn_gains['kd']:.3f}")
    
    if cc_gains:
        print(f"\nCohen-Coon Method:")
        print(f"  Kp: {cc_gains['kp']:.3f}")
        print(f"  Ki: {cc_gains['ki']:.3f}")
        print(f"  Kd: {cc_gains['kd']:.3f}")
    
    # Conservative tuning suggestion
    conservative_gains = {
        'kp': results['rise_time'] * 0.5 if results['rise_time'] else 1.0,
        'ki': 0.1,
        'kd': results['rise_time'] * 0.1 if results['rise_time'] else 0.05
    }
    
    print(f"\nConservative Method:")
    print(f"  Kp: {conservative_gains['kp']:.3f}")
    print(f"  Ki: {conservative_gains['ki']:.3f}")
    print(f"  Kd: {conservative_gains['kd']:.3f}")
    
    # Show current performance metrics
    print(f"\nCurrent System Performance:")
    print(f"  Rise Time: {results['rise_time']:.2f}s" if results['rise_time'] else "  Rise Time: N/A")
    print(f"  Settling Time: {results['settling_time']:.2f}s" if results['settling_time'] else "  Settling Time: N/A")
    print(f"  Overshoot: {results['overshoot_percent']:.1f}%")
    print(f"  Steady-State Error: {results['steady_state_error']:.2f} RPM")
    
    # Recommendations
    print(f"\nRecommendations:")
    if results['overshoot_percent'] > 20:
        print("  • High overshoot detected - consider reducing Kp and increasing Kd")
    elif results['overshoot_percent'] < 5:
        print("  • Low overshoot - can increase Kp for faster response")
    
    if results['steady_state_error'] > 2:
        print("  • Significant steady-state error - increase Ki")
    
    if results['rise_time'] and results['rise_time'] > 3:
        print("  • Slow response - increase Kp")
    elif results['rise_time'] and results['rise_time'] < 0.5:
        print("  • Very fast response - may cause instability, consider reducing Kp")
    
    return {
        'ziegler_nichols': zn_gains,
        'cohen_coon': cc_gains,
        'conservative': conservative_gains,
        'test_results': results
    }


def batch_optimization(motor, target_rpms=[25, 50, 75, 100]):
    """Perform batch optimization across multiple operating points"""
    print("\nStarting batch optimization...")
    print(f"Testing at RPM values: {target_rpms}")
    
    tuner = PIDTuner(motor)
    all_results = []
    
    # Test at each operating point
    for rpm in target_rpms:
        print(f"\nTesting at {rpm} RPM...")
        results = tuner.step_response_test(rpm, duration=8)
        
        if results:
            all_results.append(results)
            print(f"  RMSE: {results['rmse']:.2f} RPM")
            print(f"  Overshoot: {results['overshoot_percent']:.1f}%")
        else:
            print(f"  Test failed at {rpm} RPM")
    
    if not all_results:
        print("No successful tests - cannot optimize")
        return None
    
    # Calculate average performance metrics
    avg_rmse = np.mean([r['rmse'] for r in all_results])
    avg_overshoot = np.mean([r['overshoot_percent'] for r in all_results])
    avg_rise_time = np.mean([r['rise_time'] for r in all_results if r['rise_time']])
    
    print(f"\nBatch Test Summary:")
    print(f"  Average RMSE: {avg_rmse:.2f} RPM")
    print(f"  Average Overshoot: {avg_overshoot:.1f}%")
    print(f"  Average Rise Time: {avg_rise_time:.2f}s")
    
    # Generate optimized gains based on all tests
    optimized_gains = tuner.auto_tune(target_rpms)
    
    return {
        'test_results': all_results,
        'optimized_gains': optimized_gains,
        'avg_metrics': {
            'rmse': avg_rmse,
            'overshoot': avg_overshoot,
            'rise_time': avg_rise_time
        }
    }


def main():
    """Main function for PID tuning utility"""
    import argparse
    
    parser = argparse.ArgumentParser(description='PID Tuning Utility for L2DB Motors')
    parser.add_argument('--motor-id', type=int, default=1, help='Motor CAN ID (default: 1)')
    parser.add_argument('--interface', default='socketcan', help='CAN interface (default: socketcan)')
    parser.add_argument('--channel', default='can0', help='CAN channel (default: can0)')
    parser.add_argument('--auto-tune', action='store_true', help='Run automatic tuning')
    parser.add_argument('--manual', action='store_true', help='Run manual tuning session')
    parser.add_argument('--compare', action='store_true', help='Compare tuning methods')
    parser.add_argument('--batch', action='store_true', help='Run batch optimization')
    parser.add_argument('--target-rpm', type=float, default=50, help='Target RPM for tests (default: 50)')
    
    args = parser.parse_args()
    
    try:
        # Create motor driver
        motor = L2DBMotorDriver(args.interface, args.channel, args.motor_id)
        
        print(f"PID Tuning Utility for Motor {args.motor_id}")
        print(f"CAN: {args.interface} on {args.channel}")
        
        # Initialize motor
        print("\nInitializing motor...")
        if not motor.initialize():
            print("Motor initialization failed")
            return
        
        print("Enabling motor...")
        if not motor.enable():
            print("Motor enable failed")
            return
        
        if args.auto_tune:
            print("\nRunning automatic tuning...")
            tuner = PIDTuner(motor)
            results = tuner.auto_tune()
            
            print("\nAutomatic Tuning Results:")
            for method, gains in results['suggested_gains'].items():
                print(f"{method.replace('_', ' ').title()}:")
                print(f"  Kp: {gains['kp']:.3f}")
                print(f"  Ki: {gains['ki']:.3f}")
                print(f"  Kd: {gains['kd']:.3f}")
        
        elif args.manual:
            manual_tuning_session(motor)
        
        elif args.compare:
            compare_tuning_methods(motor, args.target_rpm)
        
        elif args.batch:
            batch_optimization(motor)
        
        else:
            # Default: show guide and run basic test
            print_tuning_guide()
            
            print(f"\nRunning basic step response test at {args.target_rpm} RPM...")
            tuner = PIDTuner(motor)
            results = tuner.step_response_test(args.target_rpm)
            
            if results:
                tuner.plot_step_response(results)
                
                # Get tuning suggestions
                zn_gains = tuner.ziegler_nichols_tuning(results)
                if zn_gains:
                    print(f"\nSuggested Ziegler-Nichols gains:")
                    print(f"  Kp: {zn_gains['kp']:.3f}")
                    print(f"  Ki: {zn_gains['ki']:.3f}")
                    print(f"  Kd: {zn_gains['kd']:.3f}")
        
        # Stop motor
        print("\nStopping motor...")
        motor.stop()
        motor.disable()
    
    except KeyboardInterrupt:
        print("\nTuning interrupted by user")
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if 'motor' in locals():
            try:
                motor.stop()
                motor.disable()
            except:
                pass
        L2DBMotorDriver.close_bus()


if __name__ == "__main__":
    main()