import time
import smbus2
import sys

bus = smbus2.SMBus(5)
addr = 0x40

def init_pca9685():
    # Force reset and set 50Hz frequency
    bus.write_byte_data(addr, 0x00, 0x10) # Sleep Mode
    prescale = int((25000000 / (4096 * 50)) - 1) # Should be 121 (0x79)
    bus.write_byte_data(addr, 0xFE, prescale)
    bus.write_byte_data(addr, 0x00, 0xa1) # Wake up with Auto-Increment
    time.sleep(0.005)

def set_channel_counts(channel, counts):
    reg_base = 0x06 + (4 * channel)
    bus.write_byte_data(addr, reg_base, 0x00)
    bus.write_byte_data(addr, reg_base + 1, 0x00)
    bus.write_byte_data(addr, reg_base + 2, counts & 0xFF)
    bus.write_byte_data(addr, reg_base + 3, counts >> 8)

try:
    init_pca9685()
except Exception as e:
    print(f"Error connecting to I2C-5: {e}")
    sys.exit(1)

print("PCA9685 Initialized on Bus 5!")
print("Standard Mapping Reference:")
print("  - 1000us (Full Reverse) = ~205 counts")
print("  - 1500us (Neutral)      = ~307 counts")
print("  - 2000us (Full Forward) = ~410 counts")
print("-" * 40)

# Start by sending a safe neutral signal
current_counts = 307
set_channel_counts(0, current_counts)
print(f"Currently sending Neutral ({current_counts} counts) to Channel 0.")
print("Turn on your Arrma ESC now.")

try:
    while True:
        user_input = input("\nEnter target 12-bit count (or 'q' to quit): ")
        if user_input.lower() == 'q':
            break
        
        try:
            val = int(user_input)
            if 0 <= val <= 4095:
                current_counts = val
                set_channel_counts(0, current_counts)
                print(f"Transmitting {current_counts} counts to Channel 0...")
            else:
                print("Please enter a value between 0 and 4095.")
        except ValueError:
            print("Invalid number.")

except KeyboardInterrupt:
    print("\nExiting.")
