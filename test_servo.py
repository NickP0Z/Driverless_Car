# Run this standalone, not through the ROS node
import smbus2
import time

bus = smbus2.SMBus(5)
address = 0x40

# Init PCA9685
bus.write_byte_data(address, 0x00, 0x10)
time.sleep(0.01)
bus.write_byte_data(address, 0xFE, 121)
time.sleep(0.01)
bus.write_byte_data(address, 0x00, 0xa1)
time.sleep(0.01)

# Write full left, center, full right with 2 second holds
for pulse in [204, 307, 409]:
    base_reg = 0x06 + (1 * 4)  # channel 1
    bus.write_byte_data(address, base_reg, 0x00)
    bus.write_byte_data(address, base_reg + 1, 0x00)
    bus.write_byte_data(address, base_reg + 2, pulse & 0xFF)
    bus.write_byte_data(address, base_reg + 3, (pulse >> 8) & 0xFF)
    print(f"Pulse: {pulse}")
    time.sleep(2)
