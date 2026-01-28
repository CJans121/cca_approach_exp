import cv2

def save_frame_at_timestamp(video_path, output_path, seconds):
    cap = cv2.VideoCapture(video_path)
    
    if not cap.isOpened():
        print("Error: Could not open video.")
        return

    # Convert seconds to milliseconds (OpenCV uses ms for timestamp seeking)
    timestamp_ms = seconds * 1000
    cap.set(cv2.CAP_PROP_POS_MSEC, timestamp_ms)

    # Read the frame at that specific position
    success, frame = cap.read()

    if success:
        cv2.imwrite(output_path, frame)
        print(f"Frame at {seconds}s saved to {output_path}")
    else:
        print(f"Error: Could not read frame at {seconds}s (timestamp may be out of range).")

    cap.release()

# Usage: Save frame at specified seconds timestamp as a PNG
save_frame_at_timestamp("drawer_closing_wbc.mov", "drawer_closing_wbc_start.png", 0.0)
