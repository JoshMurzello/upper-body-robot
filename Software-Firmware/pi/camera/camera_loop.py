from picamera2 import Picamera2
import time
import cv2

def main():
    picam2 = Picamera2()
    picam2.configure(picam2.create_preview_configuration(main={"size": (640, 480)}))
    picam2.start()

    time.sleep(2)

    print("Capturing frames. Press Ctrl+C to stop.")

    count = 0

    try:
        while True:
            frame = picam2.capture_array()
            count += 1

            if count % 30 == 0:
                filename = f"frame_{count}.jpg"
                cv2.imwrite(filename, frame)
                print(f"Saved {filename}")

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("Stopping camera...")

    finally:
        picam2.stop()


if __name__ == "__main__":
    main()
