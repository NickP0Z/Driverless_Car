import time
import smbus2
import threading
import sys

bus = smbus2.SMBus(5)
addr = 0x40

# Shared state between the input loop and the sender thread
current_counts = 370  # Start at your known neutral/stop point
running = True

def init_pca9685():
    bus.write_byte_data(addr, 0x00, 0x10) # Sleep
    bus.write_byte_data(addr, 0xFE, 121)  # 50Hz Prescale
    bus.write_byte_data(addr, 0x00, 0xa1) # Wake
    time.sleep(0.005)

def pwm_worker():
    """Background thread to prevent ESC failsafe timeout"""
    global current_counts, running
    reg_base = 0x06 # Channel 0
    
    while running:
        try:
            # Continuously send the current count value
            bus.write_byte_data(addr, reg_base, 0x00)
            bus.write_byte_data(addr, reg_base + 1, 0x00)
            bus.write_byte_data(addr, reg_base + 2, current_counts & 0xFF)
            bus.write_byte_data(addr, reg_base + 3, current_counts >> 8)
        except Exception:
            pass
        time.sleep(0.02) # Send at 50Hz (every 20ms)

# Initialize
init_pca9685()

# Start the continuous signal stream thread
stream_thread = threading.Thread(target=pwm_worker, daemon=True)
stream_thread.start()

print("--- Continuous Signal Stream Active ---")
print("Your ESC should now stay awake without timing out.")
print("Known working forward range: 375 to 400")

try:
    while True:
        user_input = input(f"\nEnter count (Current: {current_counts}) or 'q': ")
        if user_input.lower() == 'q':
            break
        try:
            val = int(user_input)
            if 0 <= val <= 4095:
                current_counts = val
            else:
                print("Enter a value between 0 and 4095.")
        except ValueError:
            print("Invalid number.")

except KeyboardInterrupt:
    pass
finally:
    running = False
    stream_thread.join()
    print("\nStream stopped.")
    