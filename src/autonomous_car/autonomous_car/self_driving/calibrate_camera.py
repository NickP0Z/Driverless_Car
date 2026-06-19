import numpy as np
import cv2
import time

CHECKERBOARD = (8, 5)
SQUARE_SIZE = 25.0

objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2) * SQUARE_SIZE

objpoints = []
imgpoints = []

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

print("\n=== HEADLESS CALIBRATION MODE ===")
print("Hold the flat chessboard steady in front of the lens.")
print("The script will auto-capture when it detects a clean grid.")
print("Press Ctrl+C in the terminal when you have 12+ captures to run the math.")
print("=================================\n")

captured_count = 0
last_capture_time = time.time()

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            continue
        
        frame = cv2.flip(frame, -1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Look for the board
        found, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, None)
        
        # Pacing: enforce a 2-second delay between captures so you can change angles
        if found and (time.time() - last_capture_time > 2.0):
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            
            objpoints.append(objp)
            imgpoints.append(corners2)
            captured_count += 1
            
            print(f"[{captured_count}] Target Locked! Captured stable snapshot. Shift your angle...")
            last_capture_time = time.time()
            
        time.sleep(0.05)

except KeyboardInterrupt:
    print("\nStopping stream. Analyzing captured points...")

cap.release()

# Run calculations
if captured_count >= 5:
    print(f"Processing optimization matrix using {captured_count} snapshots...")
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)
    
    print("\n" + "="*45)
    print(f"SUCCESS! Reprojection RMS Error: {ret:.4f}")
    print("="*45)
    print(f"Camera Matrix (K):\n{mtx}")
    print(f"Distortion Coefficients (D):\n{dist}")
    
    np.savez('CONE_DETECTION_CALIBRATION.npz', mtx=mtx, dist=dist)
    print("\nSaved parameters to 'CONE_DETECTION_CALIBRATION.npz'")
else:
    print(f"Aborted: Need at least 5 snapshots. Only got {captured_count}.")
    