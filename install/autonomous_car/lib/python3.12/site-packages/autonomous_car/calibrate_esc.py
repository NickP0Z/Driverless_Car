#!/usr/bin/env python3
import smbus2
import time
import sys

ADDRESS = 0x40
BUS_NUM = 5
THROTTLE_CHANNEL = 0

NEUTRAL = 307   # 1.5ms
MAX_THROTTLE = 409  # 2ms
MAX_BRAKE = 204     # 1ms

def init_pca9685(bus):
    bus.write_byte_data(ADDRESS, 0x00, 0x10)
    time.sleep(0.01)
    bus.write_byte_data(ADDRESS, 0xFE, 121)
    time.sleep(0.01)
    bus.write_byte_data(ADDRESS, 0x00, 0xa1)
    time.sleep(0.01)

def set_pwm(bus, channel, pulse):
    base_reg = 0x06 + (channel * 4)
    bus.write_byte_data(ADDRESS, base_reg, 0x00)
    bus.write_byte_data(ADDRESS, base_reg + 1, 0x00)
    bus.write_byte_data(ADDRESS, base_reg + 2, pulse & 0xFF)
    bus.write_byte_data(ADDRESS, base_reg + 3, (pulse >> 8) & 0xFF)

def main():
    try:
        bus = smbus2.SMBus(BUS_NUM)
        init_pca9685(bus)
    except Exception as e:
        print(f"Hardware Error: {e}")
        sys.exit(1)

    print("=====================================================")
    print("           ARRMA ESC HARDWARE CALIBRATION             ")
    print("=====================================================")
    print("Elevate the car so the tires are off the ground!\n")

    # Step 1: Send neutral, turn ESC on, set neutral point
    print("Step 1: Sending NEUTRAL pulse...")
    set_pwm(bus, THROTTLE_CHANNEL, NEUTRAL)
    input("Now turn the ESC on. Once on, press the SET button once (1 beep = neutral saved). Press Enter here when done...")

    # Step 2: Send full throttle, press SET
    print("\nStep 2: Sending FULL THROTTLE pulse...")
    set_pwm(bus, THROTTLE_CHANNEL, MAX_THROTTLE)
    input("Press the SET button once on the ESC (2 beeps = throttle saved). Press Enter here when done...")

    # Step 3: Send full brake, press SET
    print("\nStep 3: Sending FULL BRAKE pulse...")
    set_pwm(bus, THROTTLE_CHANNEL, MAX_BRAKE)
    input("Press the SET button once on the ESC (3 beeps = brake saved). Press Enter here when done...")

    # Step 4: Return to neutral and power off to save
    print("\nStep 4: Returning to NEUTRAL...")
    set_pwm(bus, THROTTLE_CHANNEL, NEUTRAL)
    input("Now turn the ESC off to save calibration. Press Enter to finish...")

    print("\n[SUCCESS] Calibration complete!")
    bus.close()

if __name__ == "__main__":
    main()
    