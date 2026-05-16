import RPi.GPIO as GPIO
import time, csv, sys, select, tty, termios
from datetime import datetime

ENA, ENB = 5, 6
IN1, IN2, IN3, IN4 = 7, 8, 9, 11

SENSORS = [
    ("frente", 23, 24),
    ("izq",    17, 27),
    ("der",    22, 10),
]

DIST_MAX = 80.0
LOOP_HZ  = 6

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
GPIO.setup([ENA, ENB, IN1, IN2, IN3, IN4], GPIO.OUT)
for _, trig, echo in SENSORS:
    GPIO.setup(trig, GPIO.OUT)
    GPIO.setup(echo, GPIO.IN)
    GPIO.output(trig, False)

pwm_a = GPIO.PWM(ENA, 1000); pwm_a.start(0)
pwm_b = GPIO.PWM(ENB, 1000); pwm_b.start(0)

def measure_one(trig, echo, timeout=0.025):
    GPIO.output(trig, True)
    time.sleep(0.00001)
    GPIO.output(trig, False)

    t0 = time.time()
    while GPIO.input(echo) == 0:
        if time.time() - t0 > timeout: return DIST_MAX
    t_start = time.time()
    while GPIO.input(echo) == 1:
        if time.time() - t_start > timeout: return DIST_MAX
    d = (time.time() - t_start) * 17150
    return min(d, DIST_MAX) if d > 0 else DIST_MAX

def read_all_distances():
    out = {}
    for name, trig, echo in SENSORS:
        out[name] = measure_one(trig, echo)
        time.sleep(0.03)
    return out

def set_motors(v_izq, v_der):
    v_izq = max(-1.0, min(1.0, v_izq))
    v_der = max(-1.0, min(1.0, v_der))

    GPIO.output(IN3, 1 if v_izq >= 0 else 0)
    GPIO.output(IN4, 0 if v_izq >= 0 else 1)
    pwm_b.ChangeDutyCycle(abs(v_izq) * 100)

    GPIO.output(IN1, 1 if v_der >= 0 else 0)
    GPIO.output(IN2, 0 if v_der >= 0 else 1)
    pwm_a.ChangeDutyCycle(abs(v_der) * 100)

def stop_motors():
    pwm_a.ChangeDutyCycle(0); pwm_b.ChangeDutyCycle(0)
    for p in (IN1, IN2, IN3, IN4): GPIO.output(p, 0)

def get_key():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1).lower()
    return None

vel_base = 0.6
giro_suave = 0.4
cmd_izq, cmd_der = 0.0, 0.0
grabando = False

def teclas_a_vel(k):
    if k == 'w': return  vel_base,  vel_base
    if k == 's': return -vel_base, -vel_base
    if k == 'a': return -vel_base,  vel_