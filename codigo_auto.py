import RPi.GPIO as GPIO
import math
import time

ENA, ENB = 5, 6
IN1, IN2, IN3, IN4 = 7, 8, 9, 11

SENSORS = [
    ("frente", 23, 24),
    ("izq",    17, 27),
    ("der",    22, 10),
]

DIST_MAX     = 80.0
LOOP_HZ      = 6
GAIN_IZQ     = 0.85
GAIN_DER     = 1.00
DEAD_ZONE    = 25
SAFETY_OVERRIDE = True

HIDDEN_WEIGHTS = [
    [-2.03835, 3.35693, -1.90986, 0.14410, -2.28285, 1.72055, -1.49772, 1.60070, 0.43940, 2.27312, -1.90488, -3.95304],
    [5.53834, 1.28180, 1.87919, -0.96744, 4.26294, 7.23670, -0.54053, -0.07947, 4.47475, 5.88724, -1.89351, 3.56472],
    [-6.69999, 0.18274, 3.09170, -0.66999, 0.99309, 2.75295, -1.38650, -3.02893, -8.68398, -3.95438, 1.89886, 1.87864],
]
HIDDEN_BIAS = [0.51090, -1.46194, -0.55584, 1.13445, -0.52993, -2.90592,
               0.40100, -1.39016, 0.10468, -2.19708, -0.16948, 0.68513]

OUTPUT_WEIGHTS = [
    [-1.65759,  1.86350],
    [ 1.18839,  1.12633],
    [-0.20841, -1.01622],
    [ 0.59211,  0.38083],
    [ 1.35206, -1.70917],
    [ 0.56323,  1.70306],
    [ 1.31415,  1.37460],
    [-0.56512, -0.95515],
    [ 1.54013, -1.73974],
    [-0.85371,  1.03283],
    [ 0.90146,  1.27749],
    [-0.43873,  1.66447],
]
OUTPUT_BIAS = [0.00273, -0.46606]

N_HIDDEN = len(HIDDEN_BIAS)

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
        if time.time() - t0 > timeout:
            return DIST_MAX
    t_start = time.time()
    while GPIO.input(echo) == 1:
        if time.time() - t_start > timeout:
            return DIST_MAX
    d = (time.time() - t_start) * 17150
    return min(d, DIST_MAX) if d > 0 else DIST_MAX

def read_all_distances():
    out = {}
    for name, trig, echo in SENSORS:
        out[name] = measure_one(trig, echo)
        time.sleep(0.03)
    return out

def feedforward(d_frente, d_izq, d_der):
    x = [d_frente / DIST_MAX, d_izq / DIST_MAX, d_der / DIST_MAX]
    hidden = [0.0] * N_HIDDEN

    for j in range(N_HIDDEN):
        s = HIDDEN_BIAS[j]
        for i in range(3):
            s += x[i] * HIDDEN_WEIGHTS[i][j]
        hidden[j] = math.tanh(s)

    out = [0.0, 0.0]
    for k in range(2):
        s = OUTPUT_BIAS[k]
        for j in range(N_HIDDEN):
            s += hidden[j] * OUTPUT_WEIGHTS[j][k]
        out[k] = math.tanh(s)

    return out[0], out[1]

def safety_check(d_frente, d_izq, d_der, v_izq, v_der):
    if not SAFETY_OVERRIDE:
        return v_izq, v_der

    if d_frente < 15 and (v_izq > 0.1 and v_der > 0.1):
        if d_izq > d_der:
            return -0.8, 0.8
        else:
            return 0.8, -0.8

    if d_frente < 15 and d_izq < 20 and d_der < 20:
        return -0.7, -0.7

    return v_izq, v_der

def set_motors(v_izq, v_der):
    v_izq = max(-1.0, min(1.0, v_izq)) * GAIN_IZQ
    v_der = max(-1.0, min(1.0, v_der)) * GAIN_DER

    duty_izq = abs(v_izq) * 100
    duty_der = abs(v_der) * 100

    if 0 < duty_izq < DEAD_ZONE: duty_izq = DEAD_ZONE
    if 0 < duty_der < DEAD_ZONE: duty_der = DEAD_ZONE

    GPIO.output(IN3, 1 if v_izq >= 0 else 0)
    GPIO.output(IN4, 0 if v_izq >= 0 else 1)
    pwm_b.ChangeDutyCycle(duty_izq)

    GPIO.output(IN1, 1 if v_der >= 0 else 0)
    GPIO.output(IN2, 0 if v_der >= 0 else 1)
    pwm_a.ChangeDutyCycle(duty_der)

def stop_motors():
    pwm_a.ChangeDutyCycle(0); pwm_b.ChangeDutyCycle(0)
    for p in (IN1, IN2, IN3, IN4):
        GPIO.output(p, 0)

period = 1.0 / LOOP_HZ
print("Iniciando carro autonomo. Ctrl+C para detener.\n")

try:
    while True:
        t0 = time.time()
        d = read_all_distances()

        v_izq, v_der = feedforward(d['frente'], d['izq'], d['der'])
        v_izq, v_der = safety_check(d['frente'], d['izq'], d['der'], v_izq, v_der)

        set_motors(v_izq, v_der)

        print(f"\rF:{d['frente']:5.1f} I:{d['izq']:5.1f} D:{d['der']:5.1f}  "
              f"-> izq:{v_izq:+.2f} der:{v_der:+.2f}   ",
              end='', flush=True)

        elapsed = time.time() - t0
        if elapsed < period:
            time.sleep(period - elapsed)

except KeyboardInterrupt:
    print("\nDeteniendo...")
finally:
    stop_motors()
    pwm_a.stop(); pwm_b.stop()
    GPIO.cleanup()
    print("Apagado limpio.")