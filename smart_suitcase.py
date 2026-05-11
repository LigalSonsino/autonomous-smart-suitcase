import threading
import cv2
import numpy as np
import RPi.GPIO as GPIO
import time
from picamera2 import Picamera2

# ===== GPIO pin setup =====
LEFT_PIN = 27
RIGHT_PIN = 17
FORWARD_PIN = 22
BackWard_PIN = 23

TRIG_PIN = 5
ECHO_PIN = 6

GPIO.setmode(GPIO.BCM)
GPIO.setup(LEFT_PIN, GPIO.OUT)
GPIO.setup(RIGHT_PIN, GPIO.OUT)
GPIO.setup(FORWARD_PIN, GPIO.OUT)
GPIO.setup(BackWard_PIN, GPIO.OUT)
GPIO.setup(TRIG_PIN, GPIO.OUT)
GPIO.setup(ECHO_PIN, GPIO.IN)

# ===== Speaker ====
BUZZER_PIN = 24
GPIO.setup(BUZZER_PIN, GPIO.OUT)
GPIO.output(BUZZER_PIN, False)

buzzer_pwm = GPIO.PWM(BUZZER_PIN, 3000)  # Initial frequency (high)
buzzer_lock = threading.Lock()           # To prevent overlapping beeps between thread


# ===== Camera =====
picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(main={"format": "RGB888", "size": (1240, 1080)}))
picam2.start()

# ===== Ultrasonic =====
def measure_distance():
    GPIO.output(TRIG_PIN, True)
    time.sleep(0.00001)
    GPIO.output(TRIG_PIN, False)

    start_time = time.time()
    stop_time = time.time()
    timeout = start_time + 0.1
    while GPIO.input(ECHO_PIN) == 0:
        start_time = time.time()
        if time.time() > timeout:
            return -1
    while GPIO.input(ECHO_PIN) == 1:
        stop_time = time.time()
        if time.time() > timeout:
            return -1
    elapsed_time = stop_time - start_time
    distance = (elapsed_time * 34300) / 2
    return distance

backward_active = False # Backward motion state flag

def ultrasonic_monitor():
    global backward_active   
    while True:
        distance = measure_distance()
        if distance != -1:
            print(f"Distance: {distance:.2f} cm")
            if distance <= 30:
                GPIO.output(BackWard_PIN, GPIO.HIGH)
                if not backward_active:
                    buzzer_pwm.ChangeFrequency(2600)
                    buzzer_pwm.start(70)   # Continuous tone at 70% duty cycle
                    backward_active = True
            else:
                GPIO.output(BackWard_PIN, GPIO.LOW)
                if backward_active:
                    buzzer_pwm.stop()      # Stops the sound immediately when moving away from the obstacle
                    backward_active = False

        else:
            print("Ultrasonic sensor timeout!")
        time.sleep(0.1)

ultrasonic_thread = threading.Thread(target=ultrasonic_monitor, daemon=True)
ultrasonic_thread.start()

# ===== Speaker ==========
def beep_times(n=1, freq=1500, on=0.3, off=0.08):
    with buzzer_lock:
        buzzer_pwm.ChangeFrequency(freq)
        for _ in range(n):
           buzzer_pwm.start(50)
           time.sleep(on)
           buzzer_pwm.stop()
           time.sleep(off)

# ===== Yellow color =====
yellow = [0, 255, 255]
def get_limits(color):
    hsv_color = np.uint8([[color]])
    hsv_color = cv2.cvtColor(hsv_color, cv2.COLOR_BGR2HSV)[0][0]
    lower_limit = np.array([hsv_color[0] - 10, 110, 110])
    upper_limit = np.array([hsv_color[0] + 15, 255, 255])
    return lower_limit, upper_limit
lower_yellow, upper_yellow = get_limits(color=yellow)

# ===== Tracking state & zones =====

STATE_CENTER = 0
STATE_LEFT   = 1
STATE_RIGHT  = 2
current_state = STATE_CENTER

HYST = 50  # Hysteresis

LEFT_ZONE  = 440
RIGHT_ZONE = 800

# ==== Smoothing & command hold =====
EMA_ALPHA_X = 0.45
x_ema = None

MIN_CMD_HOLD_BASE = 0.22
CURRENT_MIN_CMD_HOLD = MIN_CMD_HOLD_BASE

_last_motion = (0, 0, 0)   # (L,R,F)
_last_motion_t = time.time()

def set_motion(l, r, f):
    """
    Updates the three motion control GPIO lines (left, right, forward).
    A stop command bypasses the command hold time to stop immediately.
    """

    global _last_motion, _last_motion_t
    desired = (1 if l else 0, 1 if r else 0, 1 if f else 0)
    now = time.time()

    if desired == _last_motion:
        return

    if desired == (0, 0, 0):
        GPIO.output(LEFT_PIN,   GPIO.LOW)
        GPIO.output(RIGHT_PIN,  GPIO.LOW)
        GPIO.output(FORWARD_PIN,GPIO.LOW)
        _last_motion = desired
        _last_motion_t = now
        return

    if (now - _last_motion_t) < CURRENT_MIN_CMD_HOLD:
        return

    GPIO.output(LEFT_PIN,   GPIO.HIGH if desired[0] else GPIO.LOW)
    GPIO.output(RIGHT_PIN,  GPIO.HIGH if desired[1] else GPIO.LOW)
    GPIO.output(FORWARD_PIN,GPIO.HIGH if desired[2] else GPIO.LOW)

    _last_motion = desired
    _last_motion_t = now

# ==== Continuous gentle turning using time-based PWM ====
TURN_PWM_PERIOD = 0.14   # Total PWM cycle duration in seconds 
MIN_TURN_DUTY   = 0.25   # Minimum duty ratio allocated for turning within the cycle
MAX_TURN_DUTY   = 0.55   # Maximum duty ratio for turning (never reaches 100% to avoid sharp turns)
_turn_cycle_zero_t = time.time()

def gentle_turn(desired_state, x_use, w):
    """
    Performs a gentle turn using time-based duty-cycle control,
    combining short turning intervals with forward motion to ensure smooth and stable tracking.
    """
    global CURRENT_MIN_CMD_HOLD, _turn_cycle_zero_t

    # Compute the center of the tracking zone and half of its width
    mid = (LEFT_ZONE + RIGHT_ZONE) // 2
    half_span = (RIGHT_ZONE - LEFT_ZONE) / 2.0
    
    # Normalized distance from the center (range: 0..1)
    norm = abs(x_use - mid) / max(half_span, 1)
    if norm > 1.0:
        norm = 1.0

    # Compute duty cycle between minimum and maximum turning limits
    duty = MIN_TURN_DUTY + (MAX_TURN_DUTY - MIN_TURN_DUTY) * norm

    # Reduce command hold time to allow smooth micro-switching between commands
    CURRENT_MIN_CMD_HOLD = 0.12

    # Determine the current phase within the PWM time cycle
    now = time.time()
    elapsed = (now - _turn_cycle_zero_t)
    
    # Reset cycle reference periodically to prevent time overflow
    if elapsed > 60.0:
        _turn_cycle_zero_t = now
        elapsed = 0.0

    phase = elapsed % TURN_PWM_PERIOD
    turning_phase = (phase < duty * TURN_PWM_PERIOD)

    # Apply turning or forward motion according to the duty-cycle phase
    if turning_phase:
        if desired_state == STATE_LEFT:
            set_motion(1, 0, 0)
        else:
            set_motion(0, 1, 0)
    else:
        set_motion(0, 0, 1)  # Forward motion to stabilize tracking and avoid losing the object

def detect_yellow_circles(frame):
    hsv_image = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv_image, lower_yellow, upper_yellow)
    mask = cv2.GaussianBlur(mask, (5, 5), 2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cv2.imshow("Yellow Mask", mask)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best_circle = None
    best_area = 0
    for contour in contours:
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        if area < 300 or perimeter == 0:
            continue
        circularity = (4 * np.pi * area) / (perimeter ** 2)
        if circularity < 0.70:
            continue
        (x, y), radius = cv2.minEnclosingCircle(contour)
        x, y, radius = int(x), int(y), int(radius)
        if 2 <= radius <= 130 and area > best_area:
            best_circle = (x, y, radius)
            best_area = area

    return best_circle

def process_frame(frame):
    global x_ema, current_state, CURRENT_MIN_CMD_HOLD

    circle = detect_yellow_circles(frame)

    # Visualization: draw tracking zones and labels
    h, w = frame.shape[:2]
    cv2.line(frame, (LEFT_ZONE, 0),  (LEFT_ZONE, h),  (0, 255, 255), 2)
    cv2.line(frame, (RIGHT_ZONE, 0), (RIGHT_ZONE, h), (0, 255, 255), 2)
    cv2.putText(frame, "LEFT",   (10, 30),              cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)
    cv2.putText(frame, "CENTER", (LEFT_ZONE + 10, 30),  cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)
    cv2.putText(frame, "RIGHT",  (RIGHT_ZONE + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)

    if circle:
        x, y, radius = circle
        cv2.circle(frame, (x, y), radius, (0, 255, 0), 2)
        cv2.putText(frame, "Tracking Yellow Object", (x - 20, y - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Apply EMA smoothing to the horizontal position
        if x_ema is None:
            x_ema = float(x)
        else:
            x_ema = EMA_ALPHA_X * x + (1.0 - EMA_ALPHA_X) * x_ema
        x_use = int(x_ema)

        # Hysteresis-based state transition logic
        desired_state = current_state
        if current_state == STATE_CENTER:
            if x_use < (LEFT_ZONE - HYST):
                desired_state = STATE_LEFT
            elif x_use > (RIGHT_ZONE + HYST):
                desired_state = STATE_RIGHT
            else:
                desired_state = STATE_CENTER
        elif current_state == STATE_LEFT:
            if x_use > (LEFT_ZONE + HYST):
                desired_state = STATE_CENTER
            else:
                desired_state = STATE_LEFT
        elif current_state == STATE_RIGHT:
            if x_use < (RIGHT_ZONE - HYST):
                desired_state = STATE_CENTER
            else:
                desired_state = STATE_RIGHT

        # Execute motion command
        if desired_state == STATE_LEFT or desired_state == STATE_RIGHT:
            gentle_turn(desired_state, x_use, w)  # Smooth PWM-based turning
        else:
            CURRENT_MIN_CMD_HOLD = MIN_CMD_HOLD_BASE
            set_motion(0, 0, 1)  # Normal forward motion

        current_state = desired_state


    else:
        # No target detected: stop immediately and reset state
        set_motion(0, 0, 0)
        x_ema = None
        current_state = STATE_CENTER
        CURRENT_MIN_CMD_HOLD = MIN_CMD_HOLD_BASE

    return frame

def video_loop():
    while True:
        frame = picam2.capture_array()
        processed_frame = process_frame(frame)
        cv2.imshow("Object Tracking", processed_frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

video_thread = threading.Thread(target=video_loop)
video_thread.start()

video_thread.join()
cv2.destroyAllWindows()
picam2.stop()
#  stop PWM before cleanup
try:
    buzzer_pwm.stop()
except:
    pass
    
GPIO.cleanup()

