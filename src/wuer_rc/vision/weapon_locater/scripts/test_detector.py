#!/usr/bin/env python3
"""Manual camera test; hardware permission required. Importing is side-effect free."""


def main():
    from wuer_config import config_path, model_path as default_model_path

    import os
    import cv2
    from ultralytics import YOLO

    MODEL = default_model_path()
    DEVICE = "/dev/weapon_cam"
    WIDTH, HEIGHT = 1280, 720
    TARGET_X = 640

    print("Loading model...")
    model = YOLO(MODEL)
    print("Opening camera...")
    cap = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, 30)
    print(f"Camera: {cap.get(cv2.CAP_PROP_FRAME_WIDTH):.0f}x{cap.get(cv2.CAP_PROP_FRAME_HEIGHT):.0f}")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Missed frame")
            continue

        results = model(frame, verbose=False)
        output = frame.copy()

        boxes = results[0].boxes
        if boxes is not None and len(boxes) > 0:
            for bb in boxes.xyxy.cpu().numpy():
                x1, y1, x2, y2 = int(bb[0]), int(bb[1]), int(bb[2]), int(bb[3])
                cx = (x1 + x2) // 2
                dx = cx - TARGET_X

                cv2.rectangle(output, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.circle(output, (cx, (y1 + y2) // 2), 5, (0, 0, 255), -1)
                cv2.putText(output, f"dx={dx:+d}", (cx + 10, (y1 + y2) // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        cv2.line(output, (TARGET_X, 0), (TARGET_X, HEIGHT), (255, 0, 0), 1)
        cv2.imshow("weapon_locater", output)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
