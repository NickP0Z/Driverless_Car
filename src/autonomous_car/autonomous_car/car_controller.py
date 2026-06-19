import rclpy
from rclpy.node import Node
import smbus2
import time
import threading
import socket
import json

class UDPCarController(Node):
    def __init__(self):
        super().__init__('car_controller')
        self.i2c_lock = threading.Lock()
        
        # Initialize PCA9685 Hardware Bus
        try:
            self.bus = smbus2.SMBus(5)
            self.address = 0x40
            with self.i2c_lock:
                self.bus.write_byte_data(self.address, 0x00, 0x00)
                time.sleep(0.01)
                self.bus.write_byte_data(self.address, 0x00, 0x10) 
                time.sleep(0.01)
                self.bus.write_byte_data(self.address, 0xFE, 121) # 50Hz Standard Frame Rate
                time.sleep(0.01)
                self.bus.write_byte_data(self.address, 0x00, 0xa1) 
            self.get_logger().info("Successfully connected to PCA9685 via native Bus 5.")
        except Exception as e:
            self.get_logger().error(f"I2C Initialization Failure: {e}")

        # Hardware Pulse Centers
        self.STEER_CENTER = 307      
        self.THROTTLE_NEUTRAL = 305  
        self.target_steer_pulse = self.STEER_CENTER
        self.target_throttle_pulse = self.THROTTLE_NEUTRAL

        # Bind to Local Port 5005 to intercept laptop packets
        self.UDP_IP = "0.0.0.0" 
        self.UDP_PORT = 5005
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((self.UDP_IP, self.UDP_PORT))
        self.sock.settimeout(0.1)

        # Thread 1: High-speed asynchronous network reader
        self.network_thread = threading.Thread(target=self.rx_network_loop, daemon=True)
        self.network_thread.start()
        self.get_logger().info("UDP Telemetry Listener listening on Port 5005...")

        # Thread 2: Precise 50Hz Hardware Governor Timer
        self.hardware_timer = self.create_timer(0.02, self.update_hardware)

    def rx_network_loop(self):
        """Intercepts raw UDP packets and unpacks them with live print diagnostics."""
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                
                # Print raw packet string directly to the terminal for debugging
                raw_string = data.decode('utf-8')
                
                msg = json.loads(raw_string)
                
                # Map keys to servo values
                self.target_steer_pulse = int(self.STEER_CENTER + (msg['steer'] * 100))
                self.target_throttle_pulse = int(self.THROTTLE_NEUTRAL + (msg['speed'] * 40))
                
            except socket.timeout:
                continue
            except Exception as e:
                # This will tell us EXACTLY what broke the data parsing loop!
                self.get_logger().error(f"Network Unpack Failure: {e} | Raw Received: {data}")

    def set_pwm(self, channel, pulse):
        """Writes to physical PCA9685 registers using a strict hardware mutex lock."""
        with self.i2c_lock:
            try:
                base_reg = 0x06 + (channel * 4)
                self.bus.write_byte_data(self.address, base_reg, 0x00)
                self.bus.write_byte_data(self.address, base_reg + 1, 0x00)
                self.bus.write_byte_data(self.address, base_reg + 2, pulse & 0xFF)
                self.bus.write_byte_data(self.address, base_reg + 3, (pulse >> 8) & 0xFF)
            except Exception as e:
                self.get_logger().error(f"I2C Hardware Write Drop: {e}")

    def update_hardware(self):
            """Clamped execution safety layer with persistent bus refresh."""
            safe_steer = max(207, min(self.target_steer_pulse, 407))
            self.set_pwm(1, safe_steer) 

            safe_throttle = max(260, min(self.target_throttle_pulse, 360))
            self.set_pwm(0, safe_throttle) 

            try:
                normalized_steer = (safe_steer - self.STEER_CENTER) / 113.0
                local_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                payload = json.dumps({"steer": normalized_steer}).encode('utf-8')
                local_sock.sendto(payload, ("127.0.0.1", 5007))
            except Exception:
                pass

def main(args=None):
    rclpy.init(args=args)
    node = UDPCarController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Hard pulse to neutral on exit to prevent runaway car
        node.set_pwm(0, 307) 
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
    