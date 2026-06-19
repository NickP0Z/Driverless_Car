import time
import smbus2
import threading
import sys

bus = smbus2.SMBus(5)
addr = 0x40

# Shared state between the terminal input and the background sender thread
current_counts = 307  # Start safely at calculated Center (1500us)
running = True

def init_pca9685():
    # Force reset and set 50Hz frequency
    bus.write_byte_data(addr, 0x00, 0x10) # Sleep Mode
    prescale = 121                        # 50Hz calculation target
    bus.write_byte_data(addr, 0xFE, prescale)
    bus.write_byte_data(addr, 0x00, 0xa1) # Wake up with Auto-Increment
    time.sleep(0.005)

def pwm_worker():
    """Background thread to feed a continuous signal stream to the servo"""
    global current_counts, running
    reg_base = 0x06 + (4 * 1) # Channel 1 (Steering)
    
    while running:
        try:
            bus.write_byte_data(addr, reg_base, 0x00)
            bus.write_byte_data(addr, reg_base + 1, 0x00)
            bus.write_byte_data(addr, reg_base + 2, current_counts & 0xFF)
            bus.write_byte_data(addr, reg_base + 3, current_counts >> 8)
        except Exception:
            pass
        time.sleep(0.02) # Standard 50Hz interval update

# Initialize hardware link
try:
    init_pca9685()
except Exception as e:
    print(f"Error connecting to PCA9685 on I2C-5: {e}")
    sys.exit(1)

# Launch continuous signal transmission thread
stream_thread = threading.Thread(target=pwm_worker, daemon=True)
stream_thread.start()

print("--- Arrma Typhon Steering Target Dialer (Channel 1) ---")
print("Continuous signal streaming is ACTIVE.")
print("Calculated Unit References:")
print("  - Full LEFT Target:  246 counts (~1200us)")
print("  - CENTER Target:     307 counts (~1500us)")
print("  - Full RIGHT Target: 369 counts (~1800us)")
print("-" * 50)
print("Safety Warning: Make small incremental adjustments to prevent binding your steering linkage!")

try:
    while True:
        user_input = input(f"\nEnter steering count (Current: {current_counts}) or 'q' to quit: ")
        if user_input.lower() == 'q':
            break
        
        try:
            val = int(user_input)
            if 0 <= val <= 4095:
                current_counts = val
            else:
                print("Please enter a value between 0 and 4095.")
        except ValueError:
            print("Invalid number layout.")

except KeyboardInterrupt:
    pass
finally:
    running = False
    stream_thread.join()
    print("\nSteering dialer stream stopped cleanly.")