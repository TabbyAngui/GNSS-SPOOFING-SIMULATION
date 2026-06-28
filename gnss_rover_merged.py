import time
import math
import smbus
import RPi.GPIO as GPIO
from PIL import Image, ImageDraw, ImageFont
from luma.core.interface.serial import i2c
from luma.oled.device import ssd1306

# =========================
# CONFIG
# =========================
SPOOF_TRIGGER_DELAY = 20.0      # seconds before simulated GPS spoof fires
SPOOF_GPS_JUMP      = 3000.0    # metres the spoofed GPS claims we've jumped

# Rover / steering
DRIVE_SPEED      = 60      # PWM duty cycle 0-100
SERVO_MIN_PULSE  = 0.5     # ms at 0° servo position
SERVO_MAX_PULSE  = 2.5     # ms at 180° servo position
SERVO_CENTRE     = 90      # servo position that means "straight ahead"
ANGLE_STRAIGHT   = 0

# ── Scene 2 scripted yaw sequence ──────────────────────────
# Each step is a tuple:
#   (yaw_angle, duration_s, led, buzzer_mode, oled_label)
#
# led        : "red" | "amber" | "green"
# buzzer_mode: "blink" (red phase) | "ping" (amber phase) | "off"
#
# Sequence:
#  1. Drift RIGHT  +20° / 5s  → RED blink + buzzer blink   (spoof-induced yaw)
#  2. Correct back  -20° / 5s → AMBER blink + buzzer ping   (autopilot correcting)
#  3. On-course      0° / 7s  → GREEN solid, buzzer off
#  4. Drift LEFT   -30° / 5s  → RED blink + buzzer blink   (opposite spoof yaw)
#  5. Correct back  +30° / 5s → AMBER blink + buzzer ping   (autopilot correcting)
#  6. On-course      0° / 4s  → GREEN solid, buzzer off     (then stop)
SCENE2_SEQUENCE = [
    (+20,  5.0, "red",   "blink", "YAW RIGHT +20"),
    (-20,  5.0, "amber", "ping",  "CORRECTING -20"),
    (  0,  7.0, "green", "off",   "ON COURSE"),
    (-30,  5.0, "red",   "blink", "YAW LEFT  -30"),
    (+30,  5.0, "amber", "ping",  "CORRECTING +30"),
    (  0,  4.0, "green", "off",   "ON COURSE"),
]

# =========================
# GPIO PINS
# =========================
# --- LEDs & buzzer ---
AMBER_LED  = 23
RED_LED    = 25
GREEN_LED  = 24
BUZZER_PIN = 22

# --- Drive motors (L9110S) ---
MOTOR_A1 = 26   # front wheel
MOTOR_A2 = 19
MOTOR_C1 = 6    # rear left
MOTOR_C2 = 5
MOTOR_D1 = 27   # rear right
MOTOR_D2 = 4

# --- Steering servo ---
SERVO_PIN = 18   # hardware PWM on Pi 2W

# =========================
# GPIO INIT
# =========================
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

for pin in [GREEN_LED, AMBER_LED, RED_LED, BUZZER_PIN,
            MOTOR_A1, MOTOR_A2, MOTOR_C1, MOTOR_C2,
            MOTOR_D1, MOTOR_D2, SERVO_PIN]:
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)

# =========================
# PWM INIT
# =========================
buzzer_pwm = GPIO.PWM(BUZZER_PIN, 1000)
buzzer_pwm.start(0)

PWM_FREQ = 1000   # Hz for motor drivers
pwm_a1 = GPIO.PWM(MOTOR_A1, PWM_FREQ); pwm_a1.start(0)
pwm_a2 = GPIO.PWM(MOTOR_A2, PWM_FREQ); pwm_a2.start(0)
pwm_c1 = GPIO.PWM(MOTOR_C1, PWM_FREQ); pwm_c1.start(0)
pwm_c2 = GPIO.PWM(MOTOR_C2, PWM_FREQ); pwm_c2.start(0)
pwm_d1 = GPIO.PWM(MOTOR_D1, PWM_FREQ); pwm_d1.start(0)
pwm_d2 = GPIO.PWM(MOTOR_D2, PWM_FREQ); pwm_d2.start(0)

servo_pwm = GPIO.PWM(SERVO_PIN, 50)    # 50 Hz for hobby servo
servo_pwm.start(0)

# =========================
# I2C BUS
# =========================
bus = smbus.SMBus(1)

# =========================
# DEVICE ADDRESSES
# =========================
MPU_ADDR    = 0x68
MS5611_ADDR = 0x77
OLED_ADDR   = 0x3C

# =========================
# OLED SETUP
# =========================
serial = i2c(port=1, address=OLED_ADDR)
oled   = ssd1306(serial, width=128, height=64)
image  = Image.new("1", (oled.width, oled.height))
draw   = ImageDraw.Draw(image)
font   = ImageFont.load_default()

# =========================
# MPU REGISTERS
# =========================
PWR_MGMT_1   = 0x6B
WHO_AM_I     = 0x75
ACCEL_XOUT_H = 0x3B
TEMP_OUT_H   = 0x41
GYRO_XOUT_H  = 0x43

# =========================
# MS5611 CONSTANTS
# =========================
MS5611_RESET        = 0x1E
MS5611_ADC_READ     = 0x00
MS5611_CONV_D1_4096 = 0x48
MS5611_CONV_D2_4096 = 0x58
MS5611_PROM_BASE    = 0xA0
MS5611_COEFFS       = []

# =========================
# STATE
# =========================
gps_x0              = 0.0
alt0                = 0.0
ignore_gps          = False
spoof_triggered_once = False
scene1_start_time   = None
current_scene       = 1

# Rover driving state
rover_driving  = False
rover_steering = ANGLE_STRAIGHT

# ══════════════════════════════════════════════════════
#  OLED HELPERS
# ══════════════════════════════════════════════════════
def oled_show(lines):
    draw.rectangle((0, 0, oled.width, oled.height), outline=0, fill=0)
    y = 0
    for line in lines[:6]:
        draw.text((0, y), str(line)[:21], font=font, fill=255)
        y += 10
    oled.display(image)

def startup_screen():
    oled_show(["GNSS + ROVER", "Init sensors..."])

def error_screen(msg):
    oled_show(["ERROR", str(msg)[:21]])

# ══════════════════════════════════════════════════════
#  LED / BUZZER HELPERS
# ══════════════════════════════════════════════════════
def set_leds(g=False, a=False, r=False):
    GPIO.output(GREEN_LED, GPIO.HIGH if g else GPIO.LOW)
    GPIO.output(AMBER_LED, GPIO.HIGH if a else GPIO.LOW)
    GPIO.output(RED_LED,   GPIO.HIGH if r else GPIO.LOW)

def buzzer_off():
    buzzer_pwm.ChangeDutyCycle(0)

def alarm_red_continuous(freq=200):
    """Solid red LED + continuous drone tone."""
    buzzer_pwm.ChangeFrequency(freq)
    buzzer_pwm.ChangeDutyCycle(50)
    set_leds(r=True)

def alarm_red_blink(freq=400):
    """Blinking red LED + tone — used in Scene 2 breach."""
    buzzer_pwm.ChangeFrequency(freq)
    buzzer_pwm.ChangeDutyCycle(50)
    GPIO.output(RED_LED,   GPIO.HIGH)
    GPIO.output(AMBER_LED, GPIO.LOW)
    GPIO.output(GREEN_LED, GPIO.LOW)
    time.sleep(0.15)
    GPIO.output(RED_LED, GPIO.LOW)
    time.sleep(0.10)

def amber_blink():
    """Single amber blink — used while rover is correcting course."""
    GPIO.output(AMBER_LED, GPIO.HIGH)
    GPIO.output(RED_LED,   GPIO.LOW)
    GPIO.output(GREEN_LED, GPIO.LOW)
    buzzer_pwm.ChangeFrequency(1200)
    buzzer_pwm.ChangeDutyCycle(40)
    time.sleep(0.12)
    buzzer_pwm.ChangeDutyCycle(0)
    time.sleep(0.12)

def amber_correcting_pulse():
    """Alias kept for Scene 1 use."""
    amber_blink()

def amber_ping():
    """Single short amber LED on + single buzzer beep, then both off.
    Used in Scene 2 correction phases (continuous pinging)."""
    GPIO.output(AMBER_LED, GPIO.HIGH)
    GPIO.output(RED_LED,   GPIO.LOW)
    GPIO.output(GREEN_LED, GPIO.LOW)
    buzzer_pwm.ChangeFrequency(1500)
    buzzer_pwm.ChangeDutyCycle(40)
    time.sleep(0.08)
    buzzer_pwm.ChangeDutyCycle(0)
    GPIO.output(AMBER_LED, GPIO.LOW)
    time.sleep(0.18)

def green_extended_ping():
    set_leds(g=True)
    buzzer_pwm.ChangeFrequency(2200)
    buzzer_pwm.ChangeDutyCycle(45)
    time.sleep(0.6)
    buzzer_pwm.ChangeDutyCycle(0)

def all_safe():
    buzzer_off()
    set_leds(g=True)

def all_off():
    buzzer_off()
    set_leds()

# ══════════════════════════════════════════════════════
#  MOTOR / SERVO HELPERS
# ══════════════════════════════════════════════════════
def _duty_for_position(pos_deg):
    pulse_ms = SERVO_MIN_PULSE + (pos_deg / 180.0) * (SERVO_MAX_PULSE - SERVO_MIN_PULSE)
    return (pulse_ms / 20.0) * 100.0

def steer(angle):
    """Steer to <angle> degrees from straight. +ve = right, -ve = left."""
    global rover_steering
    pos = max(0, min(180, SERVO_CENTRE + angle))
    servo_pwm.ChangeDutyCycle(_duty_for_position(pos))
    rover_steering = angle
    direction = "RIGHT" if angle > 0 else ("LEFT" if angle < 0 else "STRAIGHT")
    print(f"  STEER -> {direction} ({angle:+.0f}°)")
    time.sleep(0.05)

def steer_straight():
    steer(ANGLE_STRAIGHT)

def _set_motor(pwm1, pin1, pwm2, pin2, speed, forward=True):
    if forward:
        pwm1.ChangeDutyCycle(speed)
        GPIO.output(pin2, GPIO.LOW)
        pwm2.ChangeDutyCycle(0)
    else:
        GPIO.output(pin1, GPIO.LOW)
        pwm1.ChangeDutyCycle(0)
        pwm2.ChangeDutyCycle(speed)

def drive_forward(speed=DRIVE_SPEED):
    global rover_driving
    _set_motor(pwm_a1, MOTOR_A1, pwm_a2, MOTOR_A2, speed, forward=True)
    _set_motor(pwm_c1, MOTOR_C1, pwm_c2, MOTOR_C2, speed, forward=True)
    _set_motor(pwm_d1, MOTOR_D1, pwm_d2, MOTOR_D2, speed, forward=True)
    rover_driving = True

def all_stop():
    global rover_driving
    for pwm in [pwm_a1, pwm_a2, pwm_c1, pwm_c2, pwm_d1, pwm_d2]:
        pwm.ChangeDutyCycle(0)
    for pin in [MOTOR_A1, MOTOR_A2, MOTOR_C1, MOTOR_C2, MOTOR_D1, MOTOR_D2]:
        GPIO.output(pin, GPIO.LOW)
    rover_driving = False

# ══════════════════════════════════════════════════════
#  MPU FUNCTIONS
# ══════════════════════════════════════════════════════
def mpu_write_reg(reg, value):
    bus.write_byte_data(MPU_ADDR, reg, value)

def mpu_read_reg(reg):
    return bus.read_byte_data(MPU_ADDR, reg)

def mpu_read_word(reg):
    high = bus.read_byte_data(MPU_ADDR, reg)
    low  = bus.read_byte_data(MPU_ADDR, reg + 1)
    return (high << 8) | low

def mpu_read_word_2c(reg):
    value = mpu_read_word(reg)
    return -((65535 - value) + 1) if value >= 0x8000 else value

def mpu_init():
    mpu_write_reg(PWR_MGMT_1, 0x00)
    time.sleep(0.1)

def read_accel():
    ax = mpu_read_word_2c(ACCEL_XOUT_H)
    ay = mpu_read_word_2c(ACCEL_XOUT_H + 2)
    az = mpu_read_word_2c(ACCEL_XOUT_H + 4)
    return ax / 16384.0, ay / 16384.0, az / 16384.0

def read_gyro():
    gx = mpu_read_word_2c(GYRO_XOUT_H)
    gy = mpu_read_word_2c(GYRO_XOUT_H + 2)
    gz = mpu_read_word_2c(GYRO_XOUT_H + 4)
    return gx / 131.0, gy / 131.0, gz / 131.0

def read_mpu_temp():
    temp_raw = mpu_read_word_2c(TEMP_OUT_H)
    return (temp_raw / 333.87) + 21.0

# ══════════════════════════════════════════════════════
#  MS5611 FUNCTIONS
# ══════════════════════════════════════════════════════
def ms5611_reset():
    bus.write_byte(MS5611_ADDR, MS5611_RESET)
    time.sleep(0.1)

def ms5611_read_prom():
    coeffs = []
    for i in range(8):
        addr = MS5611_PROM_BASE + (i * 2)
        data = bus.read_i2c_block_data(MS5611_ADDR, addr, 2)
        coeffs.append((data[0] << 8) | data[1])
    return coeffs

def ms5611_read_adc(command):
    bus.write_byte(MS5611_ADDR, command)
    time.sleep(0.01)
    data = bus.read_i2c_block_data(MS5611_ADDR, MS5611_ADC_READ, 3)
    return (data[0] << 16) | (data[1] << 8) | data[2]

def read_ms5611():
    D1 = ms5611_read_adc(MS5611_CONV_D1_4096)
    D2 = ms5611_read_adc(MS5611_CONV_D2_4096)
    C  = MS5611_COEFFS
    dT   = D2 - C[5] * 256
    TEMP = 2000 + dT * C[6] / 8388608
    OFF  = C[2] * 65536 + (C[4] * dT) / 128
    SENS = C[1] * 32768 + (C[3] * dT) / 256
    P    = (D1 * SENS / 2097152 - OFF) / 32768
    return TEMP / 100.0, P / 100.0

def pressure_to_altitude(p, p0=1013.25):
    return 44330.0 * (1.0 - (p / p0) ** (1.0 / 5.255))

# ══════════════════════════════════════════════════════
#  GPS SIMULATION
# ══════════════════════════════════════════════════════
def read_gps_sim(elapsed_in_scene1):
    global spoof_triggered_once
    if elapsed_in_scene1 is None:
        return False, 0.0, False
    if elapsed_in_scene1 >= SPOOF_TRIGGER_DELAY and not spoof_triggered_once:
        spoof_triggered_once = True
    if spoof_triggered_once:
        return True, SPOOF_GPS_JUMP, True
    return False, 0.0, False

# ══════════════════════════════════════════════════════
#  CALIBRATION
# ══════════════════════════════════════════════════════
def calibrate_initial():
    global gps_x0, alt0
    oled_show(["CALIBRATING...", "Keep still"])
    time.sleep(2)
    gps_x0 = 0.0
    _, p0 = read_ms5611()
    alt0 = pressure_to_altitude(p0)
    oled_show(["CAL DONE", "X:0.0 Y:0.0 Z:0.0", f"ALT0:{alt0:.1f}m"])
    time.sleep(2)

def get_relative_position(gps_x, altitude):
    return gps_x - gps_x0, 0.0, altitude - alt0

# ══════════════════════════════════════════════════════
#  SCENE 2: SCRIPTED YAW SEQUENCE
#
#  Scene 2 represents the aircraft NOT having bypassed
#  the GPS spoof early. The autopilot makes a series of
#  yaw corrections physically replicated by the rover's
#  steering servo. The sequence is defined in
#  SCENE2_SEQUENCE at the top of the file.
#
#  Step LED/buzzer mapping:
#    "red"   → blinking red LED + buzzer blink  (yaw drift)
#    "amber" → amber blink + continuous pings    (correction)
#    "green" → solid green, buzzer off           (on course)
# ══════════════════════════════════════════════════════
def run_scene2_sequence():
    """
    Runs the full scripted yaw sequence, then stops the rover.

    Each inner loop tick:
      - reads live accel (for X/Y dead-reckoning relative to cal zero)
        and barometer (for Z = altitude change relative to cal zero)
        and IMU temperature
      - updates the OLED with a status line + live X / Y / Z / Temp
      - drives the correct LED/buzzer pattern for the current step

    X/Y are tracked by integrating accelerometer readings from the
    calibration zero point, exactly as a real INS would.  Because the
    rover only yaws on a flat surface, Z (altitude delta) should stay
    near 0.0 m — which is the expected result and good to show live.
    """
    print("\n[SCENE 2] Starting scripted yaw sequence")
    drive_forward()

    # ── dead-reckoning state, reset to (0,0,0) at cal time ──
    dr_x = 0.0;  dr_y = 0.0
    dr_vx = 0.0; dr_vy = 0.0
    dr_last = time.time()
    G = 9.81
    DEADBAND = 0.04   # g — suppress noise
    DAMPING  = 0.92   # bleed velocity to stop drift running away

    # Status label shown on line 1 of the OLED for each LED state
    STATUS = {
        "red":   "SPOOF DETECTED",
        "amber": "COURSE CORRECTING",
        "green": "COURSE CORRECTED",
    }

    for step_idx, (yaw_angle, duration, led, buzzer_mode, label) in enumerate(SCENE2_SEQUENCE):
        print(f"\n[SCENE 2] Step {step_idx+1}: {label}  yaw={yaw_angle:+d}deg  {duration}s  led={led}")
        steer(yaw_angle)
        step_end = time.time() + duration

        while time.time() < step_end:

            # ── read sensors ──
            now = time.time()
            dt  = max(0.01, min(now - dr_last, 0.5))
            dr_last = now

            ax, ay, az = read_accel()
            ms_temp, pressure = read_ms5611()
            altitude = pressure_to_altitude(pressure)
            dz = altitude - alt0          # Z = altitude change from cal zero

            # Simple 2-axis dead-reckoning for X/Y on flat surface
            ax_c = ax if abs(ax) > DEADBAND else 0.0
            ay_c = ay if abs(ay) > DEADBAND else 0.0
            dr_vx = (dr_vx + ax_c * G * dt) * DAMPING
            dr_vy = (dr_vy + ay_c * G * dt) * DAMPING
            dr_x += dr_vx * dt
            dr_y += dr_vy * dt

            # ── OLED ──
            status_line = STATUS.get(led, label)
            oled_show([
                status_line,              # line 1 — human-readable state
                f"X:{dr_x:+.2f}m Y:{dr_y:+.2f}m",
                f"Z:{dz:+.2f}m",
                f"Temp:{ms_temp:.1f}C",
                f"Yaw:{yaw_angle:+d}deg",
            ])

            print(
                f"  SC2 | {status_line:<18} | "
                f"X={dr_x:+.3f} Y={dr_y:+.3f} Z={dz:+.3f} "
                f"T={ms_temp:.1f}C  yaw={yaw_angle:+d}"
            )

            # ── indicators ──
            if led == "red":
                GPIO.output(RED_LED,   GPIO.HIGH)
                GPIO.output(AMBER_LED, GPIO.LOW)
                GPIO.output(GREEN_LED, GPIO.LOW)
                buzzer_pwm.ChangeFrequency(400)
                buzzer_pwm.ChangeDutyCycle(50)
                time.sleep(0.15)
                GPIO.output(RED_LED, GPIO.LOW)
                buzzer_pwm.ChangeDutyCycle(0)
                time.sleep(0.10)

            elif led == "amber":
                amber_ping()   # blinks amber + short ping, ~260 ms total

            elif led == "green":
                set_leds(g=True)
                buzzer_off()
                time.sleep(0.25)

        buzzer_off()

    # ── sequence complete ──
    all_stop()
    steer_straight()
    all_off()
    oled_show(["SCENE 2 DONE", "Sequence complete"])
    print("\n[SCENE 2] Sequence complete. Rover stopped.")

# ══════════════════════════════════════════════════════
#  MAIN
# ══════════════════════════════════════════════════════
def main():
    global MS5611_COEFFS, ignore_gps, current_scene, scene1_start_time

    try:
        startup_screen()
        all_off()

        mpu_init()
        who = mpu_read_reg(WHO_AM_I)
        print(f"MPU WHO_AM_I = 0x{who:02X}")

        ms5611_reset()
        MS5611_COEFFS = ms5611_read_prom()

        oled_show(["SENSORS READY", f"WHO:0x{who:02X}"])
        time.sleep(2)

        calibrate_initial()

        # Ready for Scene 1
        all_safe()
        scene1_start_time = time.time()

        while True:
            ax, ay, az = read_accel()
            gx, gy, gz = read_gyro()
            _, pressure = read_ms5611()
            altitude    = pressure_to_altitude(pressure)

            accel_mag  = math.sqrt(ax*ax + ay*ay + az*az)
            imu_moving = abs(accel_mag - 1.0) > 0.15

            # ──────────────────────────────────────────
            # SCENE 1 — GPS spoof detection
            # ──────────────────────────────────────────
            if current_scene == 1:
                elapsed = time.time() - scene1_start_time
                gps_fix, gps_x, spoof_active = read_gps_sim(elapsed)
                current_x, current_y, current_z = get_relative_position(gps_x, altitude)

                print(
                    f"SC1 | t={elapsed:.1f}s | GPS_X={gps_x:.1f} | "
                    f"REL_X={current_x:.1f} | SPOOF={int(spoof_active)} | "
                    f"MOV={int(imu_moving)} | IGN={int(ignore_gps)}"
                )

                if spoof_active and not ignore_gps:
                    oled_show([
                        "SCENE 1 ALERT",
                        "GPS UNTRUSTED",
                        "IMU STILL",
                        f"REL_X:{current_x:+.1f}m"
                    ])
                    alarm_red_continuous(200)
                    time.sleep(1.0)

                    print("SPOOF DETECTED: GPS says move, IMU says still")
                    oled_show([
                        "SPOOFING DETECTED",
                        "IGNORE GPS",
                        "SELF-CORRECTING..."
                    ])
                    correction_end = time.time() + 2.0
                    while time.time() < correction_end:
                        amber_correcting_pulse()

                    ignore_gps = True
                    buzzer_off()

                    oled_show([
                        "GPS IGNORED",
                        "INERTIAL BACKUP",
                        "SWITCHING TO",
                        "SCENE 2..."
                    ])
                    green_extended_ping()
                    set_leds(g=True)
                    time.sleep(4.4)

                    # Advance to Scene 2 — run the scripted yaw sequence
                    current_scene = 2
                    buzzer_off()
                    # run_scene2_sequence() blocks until the full sequence
                    # completes, then the outer while-loop exits naturally
                    # because current_scene == 2 but the sequence is done.
                    run_scene2_sequence()
                    break   # exit the while-loop; program is complete

                else:
                    all_safe()
                    oled_show([
                        "SCENE 1 NORMAL",
                        f"t:{elapsed:.1f}s",
                        f"AX:{ax:+.2f}",
                        f"ALT:{altitude:+.1f}m",
                        "GPS: NO SIGNAL"
                    ])
                    time.sleep(0.3)

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("Stopped by user.")
        oled_show(["Program stopped"])
        all_stop()
        all_off()
        steer_straight()
        time.sleep(1)

    except Exception as e:
        print("Error:", e)
        error_screen(str(e))
        all_stop()
        all_off()
        time.sleep(2)

    finally:
        buzzer_pwm.stop()
        all_stop()
        servo_pwm.ChangeDutyCycle(0)
        for pwm in [pwm_a1, pwm_a2, pwm_c1, pwm_c2,
                    pwm_d1, pwm_d2, servo_pwm]:
            pwm.stop()
        GPIO.cleanup()
        print("GPIO cleaned up.")

if __name__ == "__main__":
    main()
