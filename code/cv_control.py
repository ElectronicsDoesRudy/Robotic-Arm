"""laptop side: webcam hand tracking -> 4 servo angles -> ESP32 over USB serial.
pip install opencv-python mediapipe pyserial
run:  python cv_control.py --port COM5      (mac: /dev/tty.usbserial-xxxx, linux: /dev/ttyUSB0)
keys: q quit, h send home pose, space pause/resume
mapping (start simple, tune later):
  hand left/right  -> base
  hand up/down     -> shoulder
  hand size (near/far to camera) -> elbow
  thumb-index pinch -> gripper
"""
import argparse, time
import cv2, serial
import mediapipe as mp

HOME = [90, 90, 90, 90]
LIM = [(0, 180), (10, 170), (5, 175), (40, 140)]   # keep the same as the firmware table (V2 gripper)

def lerp(v, a, b, lo, hi):
    t = min(max((v - a) / (b - a), 0.0), 1.0)
    return lo + t * (hi - lo)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--port', required=True); ap.add_argument('--cam', type=int, default=0)
    a = ap.parse_args()
    ser = serial.Serial(a.port, 115200, timeout=0.1); time.sleep(2)   # ESP32 resets when the port opens
    print(ser.readline().decode(errors='ignore').strip() or 'no OK from board (check baud/port)')
    cap = cv2.VideoCapture(a.cam)
    hands = mp.solutions.hands.Hands(max_num_hands=1, min_detection_confidence=0.6, min_tracking_confidence=0.6)
    ang = HOME[:]; smooth = 0.25; paused = False; last = 0
    while True:
        ok, frame = cap.read()
        if not ok: break
        frame = cv2.flip(frame, 1)
        res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        if res.multi_hand_landmarks and not paused:
            lm = res.multi_hand_landmarks[0].landmark
            wx, wy = lm[0].x, lm[0].y
            size = abs(lm[9].y - lm[0].y) + abs(lm[9].x - lm[0].x)          # palm length, bigger = closer
            pinch = ((lm[4].x - lm[8].x) ** 2 + (lm[4].y - lm[8].y) ** 2) ** 0.5
            want = [lerp(wx, 0.15, 0.85, 180, 0), lerp(wy, 0.85, 0.15, 30, 150),
                    lerp(size, 0.10, 0.30, 40, 150), lerp(pinch, 0.03, 0.20, LIM[3][0], LIM[3][1])]
            for i in range(4):
                want[i] = min(max(want[i], LIM[i][0]), LIM[i][1])
                ang[i] += smooth * (want[i] - ang[i])                          # low-pass so the arm doesn't twitch
            mp.solutions.drawing_utils.draw_landmarks(frame, res.multi_hand_landmarks[0], mp.solutions.hands.HAND_CONNECTIONS)
        if time.time() - last > 1 / 30:                                        # 30 Hz, also feeds the watchdog
            ser.write(('A,%d,%d,%d,%d\n' % tuple(round(x) for x in ang)).encode()); last = time.time()
        cv2.putText(frame, 'B%3d S%3d E%3d G%3d %s' % (*[round(x) for x in ang], 'PAUSED' if paused else ''), (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow('arm control', frame)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'): break
        if k == ord('h'): ang = HOME[:]
        if k == ord(' '): paused = not paused
    cap.release(); cv2.destroyAllWindows(); ser.close()

if __name__ == '__main__':
    main()
