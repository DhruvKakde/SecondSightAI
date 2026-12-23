
# ============================================================
# SecondSightAI - Shrike Lite Firmware
# RP2040 / MicroPython
#
# Features:
# - VL53L0X front obstacle detection
# - HC-SR04 ground/drop detection
# - ESP32-C3 navigation over UART
# - Bidirectional UART communication
# - Feedback prioritisation
# - Non-blocking vibration patterns
# ============================================================

import shrike
import time
import struct

from machine import Pin, I2C, UART, time_pulse_us
from vl53l0x import VL53L0X


# ============================================================
# PIN CONFIGURATION
# ============================================================

TOF_SDA = 6
TOF_SCL = 7

ULTRASONIC_TRIG = 10
ULTRASONIC_ECHO = 11

HEAD_ALERT = 28
FOOT_ALERT = 27

# UART1 - verify these pins are free on your Shrike Lite.
UART_ID = 1
UART_TX = 8
UART_RX = 9
UART_BAUD = 115200


# ============================================================
# DETECTION SETTINGS
# ============================================================

FRONT_WARNING_MM = 1500
FRONT_DANGER_MM = 750

GROUND_DROP_MM = 250

GROUND_CALIBRATION_TIME = 3000

SENSOR_INTERVAL_MS = 80

SENSOR_FAILURE_LIMIT = 5


# ============================================================
# UART PROTOCOL
# ============================================================

NAV_SYNC = 0xAA
STATUS_SYNC = 0x55

PROTOCOL_VERSION = 1

# ESP32 navigation modes
MODE_IDLE = 0
MODE_SELECT_SLOT = 1
MODE_RECORDING = 2
MODE_NAVIGATING = 3

# Navigation directions
DIR_NONE = 0
DIR_FORWARD = 1
DIR_LEFT = 2
DIR_RIGHT = 3
DIR_UTURN = 4
DIR_ARRIVED = 5
DIR_GPS_LOST = 6
DIR_WAIT = 7

# Navigation flags
FLAG_ARRIVAL = 0x01
FLAG_WARNING = 0x02

# Incoming navigation packet:
#
# [0]  Sync
# [1]  Version
# [2]  Sequence
# [3]  Mode
# [4]  Direction
# [5]  Distance low byte
# [6]  Distance high byte
# [7]  Turn angle low byte
# [8]  Turn angle high byte
# [9]  Waypoint
# [10] GPS status
# [11] Flags
# [12] CRC8
#
NAV_PACKET_SIZE = 13

# Outgoing Shrike status packet:
#
# [0] Sync
# [1] Version
# [2] Sequence
# [3] Front obstacle state
# [4] Foot obstacle state
# [5] Sensor status
# [6] System status
# [7] CRC8
#
STATUS_PACKET_SIZE = 8

UART_TIMEOUT_MS = 3000
STATUS_INTERVAL_MS = 100


# ============================================================
# PRIORITY LEVELS
# ============================================================

PRIORITY_NONE = 0
PRIORITY_NAVIGATION = 1
PRIORITY_GPS_WARNING = 2
PRIORITY_OBSTACLE_WARNING = 3
PRIORITY_OBSTACLE_DANGER = 4


# ============================================================
# HARDWARE INITIALIZATION
# ============================================================

i2c = I2C(
    1,
    sda=Pin(TOF_SDA),
    scl=Pin(TOF_SCL),
    freq=100000
)

tof = VL53L0X(i2c)
tof.start()

trig = Pin(ULTRASONIC_TRIG, Pin.OUT)
echo = Pin(ULTRASONIC_ECHO, Pin.IN)

head_alert = Pin(HEAD_ALERT, Pin.OUT)
foot_alert = Pin(FOOT_ALERT, Pin.OUT)

trig.value(0)
head_alert.value(0)
foot_alert.value(0)

uart = UART(
    UART_ID,
    baudrate=UART_BAUD,
    bits=8,
    parity=None,
    stop=1,
    tx=Pin(UART_TX),
    rx=Pin(UART_RX),
    timeout=0
)


# ============================================================
# GLOBAL STATE
# ============================================================

ground_baseline = None

head_state = 0
foot_state = 0

front_valid = False
ground_valid = False

front_failures = 0
ground_failures = 0

# Navigation data
nav_mode = MODE_IDLE
nav_direction = DIR_NONE

nav_distance = 0
nav_angle = 0

nav_waypoint = 0
nav_gps_status = 0
nav_flags = 0

nav_last_received = 0
nav_connected = False

last_nav_sequence = None
last_status_sent = 0

status_sequence = 0

# Current output state
current_priority = PRIORITY_NONE
current_pattern = None

# UART receive buffer
uart_buffer = bytearray()

# Feedback timing
pattern_start = time.ticks_ms()


# ============================================================
# CRC8
# ============================================================

def crc8(data):

    crc = 0

    for byte in data:

        crc ^= byte

        for _ in range(8):

            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF

    return crc


# ============================================================
# SENSOR FUNCTIONS
# ============================================================

def read_front_distance():

    try:

        distance = tof.read()

        if distance is None:
            return None

        if 0 < distance < 2000:
            return distance

    except Exception as e:
        print("TOF error:", e)

    return None


def read_ground_distance():

    trig.value(0)
    time.sleep_us(3)

    trig.value(1)
    time.sleep_us(10)
    trig.value(0)

    try:

        duration = time_pulse_us(
            echo,
            1,
            30000
        )

        if duration <= 0:
            return None

        distance = duration * 0.343 / 2

        if 30 < distance < 3000:
            return distance

    except Exception:
        pass

    return None


# ============================================================
# GROUND CALIBRATION
# ============================================================

def calibrate_ground():

    global ground_baseline

    print("Calibrating ground distance...")

    start = time.ticks_ms()
    readings = []

    while time.ticks_diff(
        time.ticks_ms(),
        start
    ) < GROUND_CALIBRATION_TIME:

        distance = read_ground_distance()

        if distance is not None:
            readings.append(distance)

        time.sleep_ms(100)

    if len(readings) < 5:

        print("Ground calibration failed.")

        return False

    readings.sort()

    ground_baseline = readings[len(readings) // 2]

    print(
        "Ground baseline:",
        ground_baseline,
        "mm"
    )

    return True


# ============================================================
# OBSTACLE DETECTION
# ============================================================

def update_sensors(front_distance, ground_distance):

    global head_state, foot_state
    global front_valid, ground_valid
    global front_failures, ground_failures

    # FRONT SENSOR

    if front_distance is not None:

        front_valid = True
        front_failures = 0

        if front_distance < FRONT_DANGER_MM:
            head_state = 2

        elif front_distance < FRONT_WARNING_MM:
            head_state = 1

        else:
            head_state = 0

    else:

        front_failures += 1

        if front_failures >= SENSOR_FAILURE_LIMIT:
            front_valid = False
            head_state = 0

    # GROUND SENSOR

    if ground_distance is not None:

        ground_valid = True
        ground_failures = 0

        if ground_baseline is not None:

            drop = ground_distance - ground_baseline

            if drop > GROUND_DROP_MM:
                foot_state = 2

            else:
                foot_state = 0

    else:

        ground_failures += 1

        if ground_failures >= SENSOR_FAILURE_LIMIT:
            ground_valid = False
            foot_state = 0


# ============================================================
# UART PACKET PARSING
# ============================================================

def parse_navigation_packet(packet):

    global nav_mode, nav_direction
    global nav_distance, nav_angle
    global nav_waypoint, nav_gps_status
    global nav_flags, nav_last_received
    global nav_connected, last_nav_sequence

    if len(packet) != NAV_PACKET_SIZE:
        return False

    if packet[0] != NAV_SYNC:
        return False

    if packet[1] != PROTOCOL_VERSION:
        return False

    expected_crc = crc8(packet[1:12])

    if expected_crc != packet[12]:
        return False

    sequence = packet[2]

    # Reject duplicate packets.
    if last_nav_sequence is not None:

        if sequence == last_nav_sequence:
            return False

    last_nav_sequence = sequence

    nav_mode = packet[3]
    nav_direction = packet[4]

    nav_distance = struct.unpack(
        "<H",
        packet[5:7]
    )[0]

    nav_angle = struct.unpack(
        "<h",
        packet[7:9]
    )[0]

    nav_waypoint = packet[9]
    nav_gps_status = packet[10]
    nav_flags = packet[11]

    nav_last_received = time.ticks_ms()
    nav_connected = True

    return True


def process_uart():

    global uart_buffer

    if not uart.any():
        return

    incoming = uart.read()

    if incoming is None:
        return

    uart_buffer.extend(incoming)

    # Prevent unlimited buffer growth.
    if len(uart_buffer) > 128:
        uart_buffer = uart_buffer[-NAV_PACKET_SIZE:]

    while len(uart_buffer) >= NAV_PACKET_SIZE:

        # Find packet sync byte.
        try:
            start = uart_buffer.index(NAV_SYNC)
        except ValueError:
            uart_buffer = bytearray()
            return

        if start > 0:
            uart_buffer = uart_buffer[start:]

        if len(uart_buffer) < NAV_PACKET_SIZE:
            return

        packet = uart_buffer[:NAV_PACKET_SIZE]

        if parse_navigation_packet(packet):

            del uart_buffer[:NAV_PACKET_SIZE]

        else:

            # Shift one byte and attempt resynchronisation.
            del uart_buffer[0]


# ============================================================
# UART CONNECTION STATUS
# ============================================================

def update_connection():

    global nav_connected

    if nav_connected:

        elapsed = time.ticks_diff(
            time.ticks_ms(),
            nav_last_received
        )

        if elapsed > UART_TIMEOUT_MS:

            nav_connected = False

            print("Navigation connection lost.")


# ============================================================
# SHRike STATUS TRANSMISSION
# ============================================================

def send_status():

    global status_sequence
    global last_status_sent

    now = time.ticks_ms()

    if time.ticks_diff(
        now,
        last_status_sent
    ) < STATUS_INTERVAL_MS:
        return

    last_status_sent = now

    # Sensor status bits:
    # bit 0 = front sensor valid
    # bit 1 = ground sensor valid
    # bit 2 = ground calibrated

    sensor_status = 0

    if front_valid:
        sensor_status |= 0x01

    if ground_valid:
        sensor_status |= 0x02

    if ground_baseline is not None:
        sensor_status |= 0x04

    # System status:
    # bit 0 = navigation connection alive
    # bit 1 = navigation active

    system_status = 0

    if nav_connected:
        system_status |= 0x01

    if nav_mode == MODE_NAVIGATING:
        system_status |= 0x02

    packet = bytearray([
        STATUS_SYNC,
        PROTOCOL_VERSION,
        status_sequence & 0xFF,
        head_state,
        foot_state,
        sensor_status,
        system_status
    ])

    packet.append(crc8(packet[1:]))

    uart.write(packet)

    status_sequence = (status_sequence + 1) & 0xFF


# ============================================================
# PRIORITY MANAGER
# ============================================================

def determine_priority():

    # Highest priority: immediate obstacle danger.
    if head_state == 2 or foot_state == 2:
        return PRIORITY_OBSTACLE_DANGER

    # Next: obstacle warning.
    if head_state == 1:
        return PRIORITY_OBSTACLE_WARNING

    # Navigation data is not trustworthy if disconnected.
    if not nav_connected:
        return PRIORITY_NONE

    # GPS warning while navigating.
    if (
        nav_mode == MODE_NAVIGATING
        and nav_gps_status == 0
    ):
        return PRIORITY_GPS_WARNING

    # ESP32 can explicitly indicate a warning.
    if (
        nav_mode == MODE_NAVIGATING
        and nav_flags & FLAG_WARNING
    ):
        return PRIORITY_GPS_WARNING

    # Navigation instructions.
    if (
        nav_mode == MODE_NAVIGATING
        and nav_direction != DIR_NONE
    ):
        return PRIORITY_NAVIGATION

    return PRIORITY_NONE


# ============================================================
# FEEDBACK PATTERN GENERATOR
# ============================================================

def get_navigation_pattern():

    if nav_direction == DIR_FORWARD:
        return "forward"

    if nav_direction == DIR_LEFT:
        return "left"

    if nav_direction == DIR_RIGHT:
        return "right"

    if nav_direction == DIR_UTURN:
        return "uturn"

    if nav_direction == DIR_ARRIVED:
        return "arrived"

    if nav_direction == DIR_GPS_LOST:
        return "gps_lost"

    if nav_direction == DIR_WAIT:
        return "wait"

    return None


def apply_pattern(pattern, now):

    elapsed = time.ticks_diff(
        now,
        pattern_start
    )

    # HEAD MOTOR: obstacle danger
    if pattern == "danger_head":

        head_alert.value(1)
        foot_alert.value(0)

    # FOOT MOTOR: obstacle danger
    elif pattern == "danger_foot":

        head_alert.value(0)
        foot_alert.value(1)

    # Both motors: multiple danger alerts
    elif pattern == "danger_both":

        head_alert.value(1)
        foot_alert.value(1)

    # HEAD obstacle warning
    elif pattern == "head_warning":

        head_alert.value(
            1 if elapsed % 500 < 130 else 0
        )

        foot_alert.value(0)

    # Navigation: forward
    elif pattern == "forward":

        pulse = elapsed % 1200 < 100

        head_alert.value(1 if pulse else 0)
        foot_alert.value(1 if pulse else 0)

    # Navigation: left
    elif pattern == "left":

        pulse = elapsed % 700 < 130

        head_alert.value(1 if pulse else 0)
        foot_alert.value(0)

    # Navigation: right
    elif pattern == "right":

        pulse = elapsed % 700 < 130

        head_alert.value(0)
        foot_alert.value(1 if pulse else 0)

    # Navigation: U-turn
    elif pattern == "uturn":

        phase = elapsed % 800

        head_alert.value(
            1 if phase < 150 else 0
        )

        foot_alert.value(
            1 if 250 <= phase < 400 else 0
        )

    # Destination reached
    elif pattern == "arrived":

        phase = elapsed % 1200

        pulse = (
            phase < 100
            or 200 <= phase < 300
            or 400 <= phase < 600
        )

        head_alert.value(1 if pulse else 0)
        foot_alert.value(1 if pulse else 0)

    # GPS unavailable
    elif pattern == "gps_lost":

        phase = elapsed % 800

        head_alert.value(
            1 if phase < 150 else 0
        )

        foot_alert.value(
            1 if 250 <= phase < 400 else 0
        )

    # Wait / uncertain direction
    elif pattern == "wait":

        pulse = elapsed % 1000 < 250

        head_alert.value(1 if pulse else 0)
        foot_alert.value(1 if pulse else 0)

    # No feedback
    else:

        head_alert.value(0)
        foot_alert.value(0)


# ============================================================
# FEEDBACK ARBITRATION
# ============================================================

def update_feedback():

    global current_priority
    global current_pattern
    global pattern_start

    now = time.ticks_ms()

    priority = determine_priority()

    pattern = None

    # --------------------------------------------------------
    # PRIORITY 4: OBSTACLE DANGER
    # --------------------------------------------------------

    if priority == PRIORITY_OBSTACLE_DANGER:

        if head_state == 2 and foot_state == 2:
            pattern = "danger_both"

        elif head_state == 2:
            pattern = "danger_head"

        elif foot_state == 2:
            pattern = "danger_foot"

    # --------------------------------------------------------
    # PRIORITY 3: OBSTACLE WARNING
    # --------------------------------------------------------

    elif priority == PRIORITY_OBSTACLE_WARNING:

        pattern = "head_warning"

    # --------------------------------------------------------
    # PRIORITY 2: GPS / NAVIGATION WARNING
    # --------------------------------------------------------

    elif priority == PRIORITY_GPS_WARNING:

        pattern = "gps_lost"

    # --------------------------------------------------------
    # PRIORITY 1: NAVIGATION
    # --------------------------------------------------------

    elif priority == PRIORITY_NAVIGATION:

        pattern = get_navigation_pattern()

    # --------------------------------------------------------
    # PRIORITY 0: IDLE
    # --------------------------------------------------------

    if pattern != current_pattern:

        current_pattern = pattern
        current_priority = priority

        pattern_start = now

    if pattern is None:

        head_alert.value(0)
        foot_alert.value(0)

    else:

        apply_pattern(pattern, now)


# ============================================================
# DEBUG OUTPUT
# ============================================================

def print_status(front_distance, ground_distance):

    print(
        "Front:", front_distance,
        "| Ground:", ground_distance,
        "| Head:", head_state,
        "| Foot:", foot_state,
        "| Nav:", nav_mode,
        "| Direction:", nav_direction,
        "| Waypoint:", nav_waypoint,
        "| Connected:", nav_connected,
        "| Priority:", current_priority
    )


# ============================================================
# MAIN PROGRAM
# ============================================================

def main():

    print("==============================")
    print(" SecondSightAI - Shrike Lite")
    print("==============================")

    print("Initialising UART...")

    print(
        "UART:",
        UART_ID,
        "TX:", UART_TX,
        "RX:", UART_RX,
        "Baud:", UART_BAUD
    )

    print("Calibrating ground sensor...")

    if not calibrate_ground():

        print("WARNING: Ground sensor unavailable.")

    print("Waiting for ESP32 navigation data...")

    print("System started.")

    last_debug = time.ticks_ms()

    while True:

        # 1. Read local sensors.
        front_distance = read_front_distance()
        ground_distance = read_ground_distance()

        # 2. Update obstacle detection.
        update_sensors(
            front_distance,
            ground_distance
        )

        # 3. Receive ESP32 navigation packets.
        process_uart()

        # 4. Check connection timeout.
        update_connection()

        # 5. Select highest-priority feedback.
        update_feedback()

        # 6. Send obstacle and system status to ESP32.
        send_status()

        # 7. Debug output.
        now = time.ticks_ms()

        if time.ticks_diff(now, last_debug) >= 1000:

            print_status(
                front_distance,
                ground_distance
            )

            last_debug = now

        time.sleep_ms(SENSOR_INTERVAL_MS)


# ============================================================
# STARTUP / SHUTDOWN
# ============================================================

try:

    main()

except KeyboardInterrupt:

    print("SecondSight stopped.")

finally:

    head_alert.value(0)
    foot_alert.value(0)
    trig.value(0)

    print("Outputs disabled.")
