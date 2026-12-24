from picamera2 import Picamera2
import time
import cv2

def main():
    picam2 = Picamera2()
    picam2.configure(picam2.create_preview_configuration(main={"size": (640, 480)}))
    picam2.start()

    time.sleep(2)

    frame = picam2.capture_array()
    cv2.imwrite("test_frame.jpg", frame)

    picam2.stop()

    print("Saved test_frame.jpg")

if __name__ == "__main__":
    main()
