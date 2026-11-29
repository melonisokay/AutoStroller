import asyncio
import struct
import spidev
from gpiozero import DigitalOutputDevice, Button, LED
from rpi_hardware_pwm import HardwarePWM
from bless import BlessServer, BlessGATTCharacteristic, GATTCharacteristicProperties, GATTAttributePermissions

# MACROS
FORWARD = 1
REVERSE = 2
STOPPED = 3

DIR1_PIN = 16      # DIR control for motor 1 on GPIO16
DIR2_PIN = 6       # DIR control for motor 2 on GPIO6
MAGNET_PIN1 = 27   # Magnet/enable pin 1 on GPIO27
MAGNET_PIN2 = 18   # Magnet/enable pin 2 on GPIO18
BAIL_PIN = 17      # Bail bar button on GPIO17

RANGE_MIN = 0.4572  # 18 inches in meters
RANGE_MAX = 0.6096  # 24 inches in meters
IDEAL_DIS = (RANGE_MIN + RANGE_MAX) / 2.0
DEADBAND_M = 0.006  # ~0.24 in deadband around ideal to prevent micro-jitter
MOVE_DELTA = 0.03   # Minimum distance change (m) when resuming from STOPPED

MIN_ACTIVE_DUTY = 0.15
MAX_DUTY = 0.85
MAX_STEP_PER_TICK = 0.03  # Max duty change per 0.05s loop tick (~0.60/sec smooth ramp)
EMA_ALPHA = 0.25           # Smoothing factor for incoming BLE distance (0 < alpha <= 1)

# UUID blocks correspond to Swift configurations
SERVICE_UUID = "4A98C721-1234-ABCD-EF01-9876543210AB"
CHAR_UUID    = "4A98C722-1234-ABCD-EF01-9876543210AB"

# Globals
raw_distance = 0.0
smoothed_distance = None
previous_distance = None
pot_reading = True
mode = STOPPED
current_duty = 0.0
button_press_count = 0


def Bail_pressed():
    global button_press_count, pot_reading
    button_press_count += 1
    pot_reading = True
    print(f"Button pressed ({button_press_count})")


def Bail_released():
    global button_press_count, pot_reading
    button_press_count += 1
    pot_reading = False
    print(f"Button released ({button_press_count}) - pausing motor control")


BailBar = Button(BAIL_PIN, pull_up=True, bounce_time=0.3)
BailBar.when_pressed = Bail_pressed
BailBar.when_released = Bail_released

PWM0 = HardwarePWM(pwm_channel=0, hz=18000)  # GPIO12
PWM1 = HardwarePWM(pwm_channel=1, hz=18000)  # GPIO13
MAG15 = LED(MAGNET_PIN1)
MAG18 = LED(MAGNET_PIN2)

# NOTE: DIR off = clockwise, DIR on = counter-clockwise
DIR1 = DigitalOutputDevice(DIR1_PIN, initial_value=True)
DIR2 = DigitalOutputDevice(DIR2_PIN, initial_value=False)

# MCP3008 ADC Setup for channel 0
spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 1800000


def init_pwm():
    PWM0.start(0)
    PWM1.start(0)
    MAG15.on()
    MAG18.on()


def apply_pwm(duty_value: float):
    clamped = max(0.0, min(MAX_DUTY, duty_value))
    pct = round(clamped * 100.0, 2)
    PWM0.change_duty_cycle(pct)
    PWM1.change_duty_cycle(pct)
    return clamped


async def ramp_duty_to(target_duty: float, step: float = MAX_STEP_PER_TICK, tick_s: float = 0.05):
    global current_duty
    target = max(0.0, min(MAX_DUTY, target_duty))
    while abs(target - current_duty) > 1e-4:
        if not pot_reading:
            target = 0.0
        diff = target - current_duty
        if abs(diff) <= step:
            current_duty = target
        else:
            current_duty += step if diff > 0 else -step
        current_duty = apply_pwm(current_duty)
        await asyncio.sleep(tick_s)


def set_direction(new_mode: int):
    global mode
    mode = new_mode
    if mode == FORWARD:
        DIR1.on()
        DIR2.off()
    elif mode == REVERSE:
        DIR1.off()
        DIR2.on()
    else:
        mode = STOPPED


def compute_target_duty(dist_m: float, active_mode: int) -> float:
    # Map distance inside [RANGE_MIN, RANGE_MAX] proportionally
    span = RANGE_MAX - RANGE_MIN
    # Closer to RANGE_MIN (18 in) -> higher factor; closer to RANGE_MAX (24 in) -> lower factor
    closeness = max(0.0, min(1.0, (RANGE_MAX - dist_m) / span))
    if active_mode == FORWARD:
        return MIN_ACTIVE_DUTY + (MAX_DUTY - MIN_ACTIVE_DUTY) * closeness
    if active_mode == REVERSE:
        return MIN_ACTIVE_DUTY + (MAX_DUTY - MIN_ACTIVE_DUTY) * (1.0 - closeness)
    return 0.0


def write_request_handler(characteristic: BlessGATTCharacteristic, data: bytearray):
    global raw_distance
    try:
        if len(data) == 8:
            dist, azimuth_radians = struct.unpack("<ff", data)
            raw_distance = dist
            azimuth_degrees = azimuth_radians * (180.0 / 3.1415926535)
            print(
                f"Received -> Distance: {raw_distance:.3f}m ({raw_distance * 39.3701:.1f} in) | "
                f"Azimuth: {azimuth_radians:.2f} rad ({azimuth_degrees:.1f} deg)"
            )
        else:
            print(f"Received unexpected payload length: {len(data)} bytes")
    except Exception as e:
        print(f"Error parsing inbound telemetry payload packet: {e}")


async def control_loop():
    global smoothed_distance, previous_distance, current_duty

    while True:
        await asyncio.sleep(0.05)  # 20 Hz non-blocking control tick

        if not pot_reading:
            if current_duty > 0.0:
                await ramp_duty_to(0.0, step=0.05, tick_s=0.04)
            set_direction(STOPPED)
            continue

        # Smooth BLE distance with EMA
        if smoothed_distance is None:
            smoothed_distance = raw_distance
        else:
            smoothed_distance = EMA_ALPHA * raw_distance + (1.0 - EMA_ALPHA) * smoothed_distance

        curr_dis = smoothed_distance

        # Out of 18-24 inch window: smoothly stop
        if curr_dis < RANGE_MIN or curr_dis > RANGE_MAX:
            if current_duty > 0.0 or mode != STOPPED:
                print(f"Out of 18-24 in window ({curr_dis:.3f}m) -> stopping")
                set_direction(STOPPED)
                await ramp_duty_to(0.0, step=0.04, tick_s=0.05)
            previous_distance = curr_dis
            continue

        # Inside 18-24 inch window: determine or maintain direction
        if mode == STOPPED:
            if previous_distance is not None:
                delta = curr_dis - previous_distance
                if delta >= MOVE_DELTA:
                    set_direction(REVERSE)
                elif delta <= -MOVE_DELTA:
                    set_direction(FORWARD)
            # Default to FORWARD if entering window cleanly without prior delta
            if mode == STOPPED and abs(curr_dis - IDEAL_DIS) > DEADBAND_M:
                set_direction(FORWARD if curr_dis >= IDEAL_DIS else REVERSE)

        previous_distance = curr_dis

        # Near ideal center: hold steady smoothly
        if abs(curr_dis - IDEAL_DIS) <= DEADBAND_M:
            continue

        target = compute_target_duty(curr_dis, mode)
        if abs(target - current_duty) >= 0.005:
            await ramp_duty_to(target, step=MAX_STEP_PER_TICK, tick_s=0.05)


async def run_server():
    print("Initializing Raspberry Pi 5 Custom BLE GATT Core Server Node...")
    server = BlessServer(name="Pi5-GATT-Server")

    await server.add_new_service(SERVICE_UUID)
    await server.add_new_characteristic(
        SERVICE_UUID,
        CHAR_UUID,
        properties=GATTCharacteristicProperties.write_without_response | GATTCharacteristicProperties.write,
        permissions=GATTAttributePermissions.writeable,
        value=bytearray([0x00, 0x00, 0x00, 0x00]),
    )
    server.write_request = write_request_handler

    init_pwm()
    print("GATT Profile Online. Advertising payload target to iOS device...")
    await server.start()

    loop_task = asyncio.create_task(control_loop())
    try:
        while True:
            await asyncio.sleep(1.0)
    except (asyncio.CancelledError, KeyboardInterrupt):
        print("Shutting down GATT Server and motors...")
    finally:
        loop_task.cancel()
        await asyncio.gather(loop_task, return_exceptions=True)
        apply_pwm(0.0)
        PWM0.stop()
        PWM1.stop()
        MAG15.off()
        MAG18.off()
        spi.close()
        await server.stop()


def Read_Channel_0(channel):
    adc = spi.xfer2([1, (8 + channel) << 4, 0])
    return ((adc[1] & 3) << 8) + adc[2]


if __name__ == "__main__":
    try:
        asyncio.run(run_server())
    except KeyboardInterrupt:
        pass