import cv2
from flask import Flask, Response
import threading
import time
import socket
import json
import math

app = Flask(__name__)

output_frame = None
lock = threading.Lock()

# Global variable to track steering angle (-1.0 to 1.0)
current_steer = 0.0 

def rx_steering_telemetry():
    """Listens on a secondary port to catch local telemetry data."""
    global current_steer
    # Listen on port 5007 so it doesn't conflict with the main car controller
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 5007))
    sock.settimeout(0.1)
    
    while True:
        try:
            data, addr = sock.recvfrom(1024)
            msg = json.loads(data.decode('utf-8'))
            # Expecting 'steer' key from the stream (-1.0 to 1.0)
            current_steer = float(msg.get('steer', 0.0))
        except socket.timeout:
            continue
        except Exception:
            pass

def capture_frames():
    global output_frame, lock, current_steer
    
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not cap.isOpened():
        print("Error: Could not open video device.")
        return

    while True:
        ret, frame = cap.read()
        if not ret:
            continue
        
        frame = cv2.flip(frame, -1)
        
        # --- DRAW THE STEERING OVERLAY ---
        # Center point of the gauge near the bottom of the screen
        center_x = 320
        center_y = 420
        radius = 50
        
        # Draw a static background arc reference line (neutral horizon)
        cv2.line(frame, (center_x - radius, center_y), (center_x + radius, center_y), (100, 100, 100), 2)
        cv2.circle(frame, (center_x, center_y), 3, (0, 255, 0), -1)
        
        # Map steering float (-1.0 to 1.0) to an angle in radians 
        # Max deflection angle of roughly 45 degrees left or right
        angle_rad = (current_steer * (math.pi / 4)) + (math.pi / 2)
        
        # Compute end point of the dynamic steering indicator needle
        end_x = int(center_x - radius * math.cos(angle_rad))
        end_y = int(center_y + radius * math.sin(angle_rad))
        
        # Draw the dynamic steering indicator needle (Bright Cyan color)
        cv2.line(frame, (center_x, center_y), (end_x, end_y), (255, 255, 0), 4)
        
        # Print text readout overlay
        steer_percentage = int(current_steer * 100)
        cv2.putText(frame, f"STEER: {steer_percentage}%", (center_x - 55, center_y + 25), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        # ---------------------------------
        
        with lock:
            output_frame = frame.copy()
        time.sleep(0.001)

def generate_mjpeg():
    global output_frame, lock
    while True:
        with lock:
            if output_frame is None:
                continue
            flag, encodedImage = cv2.imencode(".jpg", output_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 45])
            if not flag:
                continue
        yield(b'--frame\r\n' b'Content-Type: image/jpeg\r\n\r\n' + bytearray(encodedImage) + b'\r\n')
        time.sleep(0.033) 

@app.route("/video_feed")
def video_feed():
    return Response(generate_mjpeg(), mimetype="multipart/x-mixed-replace; boundary=frame")

def main():
    # Thread 1: Read camera frames
    t1 = threading.Thread(target=capture_frames)
    t1.daemon = True
    t1.start()

    # Thread 2: Catch steering packets from laptop
    t2 = threading.Thread(target=rx_steering_telemetry)
    t2.daemon = True
    t2.start()

    app.run(host="0.0.0.0", port=5006, debug=False, threaded=True)

if __name__ == "__main__":
    main()
    