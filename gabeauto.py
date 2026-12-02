from rpi_hardware_pwm import HardwarePWM
from gpiozero import DigitalOutputDevice, Button, LED
import asyncio
import struct
import threading
from bless import BlessServer, BlessGATTCharacteristic, GATTCharacteristicProperties, GATTAttributePermissions

### MACROS
FORWARD = 1
REVERSE = 2
STOPPED = 3

DIR1_PIN = 16     # DIR control for motor 1 on GPIO16
DIR2_PIN = 6      # DIR control for motor 2 on GPIO6
MAGNET_PIN1 = 27  # Magnet/enable pin 1 on GPIO27
MAGNET_PIN2 = 18  # Magnet/enable pin 2 on GPIO18
BAIL_PIN = 17     # Bail bar / deadman switch on GPIO17

# Distance thresholds in meters (18 in = 0.4572 m, 24 in = 0.6096 m)
MIN_DIST = 0.5
MAX_DIST = 0.7
BUFF_DIST = 0.04  # Wider deadband (4 cm) to reduce boundary jitter

# Duty cycle bounds (0.0 to 1.0) and smooth ramp timing
CRUISE_DUTY = 0.18
MIN_DUTY = 0.08
MAX_DUTY = 0.40
DUTY_STEP = 0.02
LOOP_PERIOD = 0.08
DECEL_DURATION = 0.45  # Seconds to decelerate smoothly from MAX_DUTY to 0
ACCEL_DURATION = 0.25  # Seconds to ramp up to target duty
RAMP_TICK = 0.025      # 25 ms smooth update interval

# UUID blocks correspond to Swift configurations
SERVICE_UUID = "4A98C721-1234-ABCD-EF01-9876543210AB"
CHAR_UUID    = "4A98C722-1234-ABCD-EF01-9876543210AB"

### Globals & Hardware Setup
dist = 0.0
azimuth_radians = 0.0
data_lock = threading.Lock()
motor_lock = threading.Lock()
stop_event = threading.Event()
pot_reading = True
mode = FORWARD
duty = 0.0

BailBar = Button(BAIL_PIN, pull_up=True, bounce_time=0.1)

PWM0 = HardwarePWM(pwm_channel=0, hz=18000) # GPIO12
PWM1 = HardwarePWM(pwm_channel=1, hz=18000) # GPIO13
PWM0.start(0)
PWM1.start(0)

MAG15 = LED(MAGNET_PIN1)
MAG18 = LED(MAGNET_PIN2)
MAG15.on()
MAG18.on()

# NOTE: DIR off = clockwise, DIR on = counter-clockwise
DIR1 = DigitalOutputDevice(DIR1_PIN, initial_value=True)
DIR2 = DigitalOutputDevice(DIR2_PIN, initial_value=False)


def set_pwm_duty(val: float):
    global duty
    clamped = max(0.0, min(MAX_DUTY, round(val, 4)))
    if 0.0 < clamped < MIN_DUTY:
        clamped = MIN_DUTY
    duty = clamped
    pct = duty * 100.0
    PWM0.change_duty_cycle(pct)
    PWM1.change_duty_cycle(pct)


def update_direction(new_mode: int):
    global mode
    mode = new_mode
    if mode == FORWARD:
        DIR1.on()
        DIR2.off()
    elif mode == REVERSE:
        DIR1.off()
        DIR2.on()


def ramp_to_duty(target_value: float, duration: float | None = None):
    with motor_lock:
        start_val = duty
        end_val = max(0.0, min(MAX_DUTY, target_value))
        if 0.0 < end_val < MIN_DUTY:
            end_val = MIN_DUTY

        if abs(end_val - start_val) < 1e-4:
            set_pwm_duty(end_val)
            return

        if duration is None:
            is_decel = end_val < start_val
            base_time = DECEL_DURATION if is_decel else ACCEL_DURATION
            duration = max(0.08, base_time * (abs(end_val - start_val) / MAX_DUTY))

        steps = max(1, int(duration / RAMP_TICK))
        for s in range(1, steps + 1):
            if stop_event.is_set() and end_val > 0.0:
                end_val = 0.0
            frac = s / steps
            # Ease-out curve softens deceleration to reduce weight transfer and wheelies
            eased = 1.0 - ((1.0 - frac) ** 2) if end_val < start_val else frac
            next_val = start_val + (end_val - start_val) * eased
            set_pwm_duty(next_val)
            if s < steps:
                threading.Event().wait(RAMP_TICK)


def stop_and_switch_direction(new_mode: int, cruise_val: float = CRUISE_DUTY):
    with motor_lock:
        # Smoothly decelerate all the way to zero first
        start_val = duty
        if start_val > 0.0:
            steps = max(1, int(DECEL_DURATION / RAMP_TICK))
            for s in range(1, steps + 1):
                frac = s / steps
                eased = 1.0 - ((1.0 - frac) ** 2)
                set_pwm_duty(start_val * (1.0 - eased))
                threading.Event().wait(RAMP_TICK)
        else:
            set_pwm_duty(0.0)

        # Brief settle pause before flipping direction pins
        threading.Event().wait(0.10)
        update_direction(new_mode)

        if stop_event.is_set():
            set_pwm_duty(0.0)
            return

        # Gentle ramp into cruise duty
        steps = max(1, int(ACCEL_DURATION / RAMP_TICK))
        for s in range(1, steps + 1):
            set_pwm_duty(cruise_val * (s / steps))
            threading.Event().wait(RAMP_TICK)


def bail_pressed():
    global pot_reading
    pot_reading = True
    stop_event.clear()
    print("Bail bar pressed: motion enabled")


def bail_released():
    global pot_reading
    pot_reading = False
    stop_event.set()
    print("Bail bar released: stopping motors")
    ramp_to_duty(0.0, duration=0.25)


BailBar.when_pressed = bail_pressed
BailBar.when_released = bail_released


def write_request_handler(characteristic: BlessGATTCharacteristic, data: bytearray):
    global dist, azimuth_radians
    try:
        if len(data) == 8:
            new_dist, new_az = struct.unpack('<ff', data)
            with data_lock:
                dist = new_dist
                azimuth_radians = new_az
            az_deg = new_az * (180.0 / 3.1415926535)
            print(f"Received -> Distance: {new_dist:.2f}m | Azimuth: {new_az:.2f} rad ({az_deg:.1f} deg)")
        else:
            print(f"Received unexpected payload length: {len(data)} bytes")
    except Exception as e:
        print(f"Error parsing inbound telemetry payload packet: {e}")


def cleanup_hardware():
    with motor_lock:
        set_pwm_duty(0.0)
    PWM0.stop()
    PWM1.stop()
    MAG15.off()
    MAG18.off()
    MAG15.close()
    MAG18.close()


async def run_server():
    print("Initializing Raspberry Pi 5 Custom BLE GATT Core Server Node...")
    server = BlessServer(name="Pi5-GATT-Server")

    await server.add_new_service(SERVICE_UUID)
    await server.add_new_characteristic(
        SERVICE_UUID,
        CHAR_UUID,
        properties=GATTCharacteristicProperties.write_without_response | GATTCharacteristicProperties.write,
        permissions=GATTAttributePermissions.writeable,
        value=bytearray([0x00, 0x00, 0x00, 0x00])
    )

    server.write_request = write_request_handler
    print("GATT Profile Online. Advertising payload target to iOS device...")
    await server.start()

    lower_bound = MIN_DIST - BUFF_DIST
    upper_bound = MAX_DIST + BUFF_DIST

    try:
        while True:
            await asyncio.sleep(LOOP_PERIOD)

            if not pot_reading or stop_event.is_set():
                ramp_to_duty(0.0)
                continue

            with data_lock:
                current_dist = dist

            # No valid distance reading yet
            if current_dist <= 0.0:
                ramp_to_duty(0.0)
                continue

            # Inside target distance band: smoothly come to a stop / hold position
            if lower_bound <= current_dist <= upper_bound:
                ramp_to_duty(0.0)

            # Too close (< lower_bound): move FORWARD to increase distance
            elif current_dist < lower_bound:
                if mode == FORWARD:
                    target = CRUISE_DUTY if duty == 0.0 else duty + DUTY_STEP
                    ramp_to_duty(target)
                else:
                    stop_and_switch_direction(FORWARD, CRUISE_DUTY)

            # Too far (> upper_bound): move REVERSE to decrease distance
            elif current_dist > upper_bound:
                if mode == REVERSE:
                    target = CRUISE_DUTY if duty == 0.0 else duty + DUTY_STEP
                    ramp_to_duty(target)
                else:
                    stop_and_switch_direction(REVERSE, CRUISE_DUTY)

    except (KeyboardInterrupt, asyncio.CancelledError):
        print("Shutting down GATT Server...")
    finally:
        cleanup_hardware()
        await server.stop()


if __name__ == "__main__":
    asyncio.run(run_server())