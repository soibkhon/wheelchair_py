from simple_pid import PID
import time
import matplotlib.pyplot as plt

# Simulated system (e.g., first-order lag system)
class SimulatedSystem:
    def __init__(self):
        self.value = 0  # Current system output
        self.k = 0.1    # System gain factor (how responsive it is)

    def update(self, input_signal):
        # Simulate system dynamics (very simplified)
        # New value is previous value plus some response to the input
        self.value += self.k * (input_signal - self.value)
        return self.value

# Create PID controller: Kp=1, Ki=0.1, Kd=0.05, target value = 1
pid = PID(5, 0.1, 0.05, setpoint=1)

# Create simulated system
system = SimulatedSystem()

# Data storage for plotting
values = []
times = []
control_signals = []

start_time = time.time()
current_time = 0

# Run the control loop for 10 seconds
while current_time < 10:
    v = system.value

    # Compute PID output
    control = pid(v)

    # Feed PID output to the system
    new_value = system.update(control)

    # Save for plotting
    current_time = time.time() - start_time
    values.append(new_value)
    times.append(current_time)
    control_signals.append(control)

    time.sleep(0.05)  # Simulate time delay (20 Hz control loop)

# Plot the results
plt.plot(times, values, label="System Output")
plt.plot(times, control_signals, label="PID Output", linestyle='--')
plt.axhline(1, color='gray', linestyle=':', label="Setpoint")
plt.xlabel("Time (s)")
plt.ylabel("Value")
plt.legend()
plt.title("PID Control of a Simulated System")
plt.grid()
plt.show()
