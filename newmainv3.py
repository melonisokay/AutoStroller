# ECE 4960
# Motor control
# Samuel Gue, Lydia Heath, Gabriel Ruiz, Marilyn Turner, Sabrina Weng

import time
import signal
import threading
import asyncio
import spidev
import smbus2
import sys
import glob
import struct
import cv2
from bless import BlessServer, BlessGATTCharacteristic, GATTCharacteristicProperties, GATTAttributePermissions
from DFRobot_RaspberryPi_A02YYUW import DFRobot_A02_Distance as Board
from rpi_hardware_pwm import HardwarePWM
from gpiozero import DigitalOutputDevice, Button, MCP3008, LED
from time import sleep
from PySide6.QtCore import Qt, QTimer, QThread, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QProgressBar, QFrame, QStackedWidget, QSizePolicy
)

###################### MACROS ######################

# Pins
CAMERA_SWITCH_PIN = 5  # Camera enable pin on GPIO5
MODE_MANUAL_PIN   = 19 # Mode switch pin for manual mode on GPIO19
MODE_AUTO_PIN     = 20 # Mode switch pin for automatic mode on GPIO20
BAIL_PIN          = 24 # Bail Bar switch for GPIO24
MAGNET_PIN1       = 27 # PWM/clutch signal for M1 on GPIO27
MAGNET_PIN2       = 18 # PWM/clutch signal for M2 on GPIO18
DIR1_PIN          = 16 # DIR control for motor 1 on GPIO16
DIR2_PIN          = 6  # DIR control for motor 2 on GPIO6
REED_PIN          = 17 # Reed switch for GPIO17

# Duty cycle
DUTY_CYCLE = 0 # Duty cycle for PWM control (0.0 to 1.0)
MAX_DUTY = 0.5
MIN_DUTY = 0.15
CURRENT_SPEED = 0

# Modes
MANUAL = "MANUAL"
ASSIST = "ASSIST"
AUTO = "AUTOMATIC"

# Directions for Autonomous
FORWARD = 1 # Autonomous mode forward direction
REVERSE = 2 # Autonomous mode reverse direction
STOPPED = 3 # Autonomous mode stopped state

# Dashboard
I2C_BUS = 1              # I2C bus number for INA226
INA226_ADDR = 0x40       # INA226 I2C address
SHUNT_OHMS = 0.002       # Shunt resistor value in ohms
MIN_VOLTAGE = 11.54       # Minimum voltage threshold for battery
MAX_VOLTAGE = 13.34      # Maximum voltage threshold for battery
MAX_SPEED_MPH = 3.27272  # Speed mapping (0-100% duty cycle -> 0 to MAX_SPEED_MPH)
REG_CONFIG = 0x00        # Configuration register for INA226
REG_SHUNT_VOLTAGE = 0x01 # Shunt voltage register for INA226
REG_BUS_VOLTAGE = 0x02   # Bus voltage register for INA226

# Distance thresholds in meters (18 in = 0.4572 m, 24 in = 0.6096 m)
MIN_DIST = 0.5
MAX_DIST = 0.7
BUFF_DIST = 0.04  # Wider deadband (4 cm) to reduce boundary jitter

# Duty cycle bounds (0.0 to 1.0) and smooth ramp timing
CRUISE_DUTY = 0.18
MIN_DUTY_AUTO = 0.08
MAX_DUTY_AUTO = 0.40
DUTY_STEP = 0.02
LOOP_PERIOD = 0.08
DECEL_DURATION = 0.45  # Seconds to decelerate smoothly from MAX_DUTY_AUTO to 0
ACCEL_DURATION = 0.25  # Seconds to ramp up to target duty
RAMP_TICK = 0.025      # 25 ms smooth update interval

# UUID blocks correspond to Swift configurations
SERVICE_UUID = "4A98C721-1234-ABCD-EF01-9876543210AB"
CHAR_UUID    = "4A98C722-1234-ABCD-EF01-9876543210AB"
###################### CODE ######################

def set_active_mode(new_mode: str):
    global mode
    with mode_lock:
        mode = new_mode

def get_active_mode() -> str:
    with mode_lock:
        return mode

def read_switch_mode() -> str:
    if not GPIO_AVAILABLE:
        return ASSIST
    a_pressed = mode_pin_a.is_pressed
    b_pressed = mode_pin_b.is_pressed
    if a_pressed and not b_pressed:
        return MANUAL
    elif b_pressed and not a_pressed:
        return AUTO
    else:
        return ASSIST

def sync_mode_from_switches():
    new_mode = read_switch_mode()
    if get_active_mode() != new_mode:
        set_active_mode(new_mode)

# POTENTIOMETER FUNCTIONS
def Read_Channel_0(channel):
    adc = spi.xfer2([1, (8 + channel) << 4, 0])
    Potdata = ((adc[1] & 3) << 8) + adc[2]
    return Potdata

# BUTTON FUNCTIONS
# When the button is pressed, allow reading/motion
def Bail_pressed():
    global i, driving
    i += 1
    driving = True
    stop_event.clear()
    print(f"button is pressed {i}\n")

# When the button is released, stop motion
def Bail_released():
    global i, driving
    i += 1
    driving = False
    stop_event.set()
    print(f"button is released {i}\n")

def Reed_pressed():
    global j, driving2
    j += 1
    driving2 = True
    stop_event.clear()
    print(f"button is pressed {i}\n")

# When the button is released, stop motion
def Reed_released():
    global j, driving2
    j += 1
    driving2 = False
    stop_event.set()
    print(f"button is released {i}\n")

# MOTOR FUNCTIONS
# Utilizes current value and linear equation to step down motor speed
def Slow_down(current_value):
    global DUTY_CYCLE
    if (not clear_path) and object_approaching:
        time_limit = 2 # motor stops in 2.5 seconds
        print("Stopping Motor 2")
        slope = -1*current_value/time_limit
        for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
            DUTY_CYCLE = round(slope* (i/2) + current_value, 2)
            print(f"{i} Duty Cycle {DUTY_CYCLE}")
            PWM1.change_duty_cycle(DUTY_CYCLE*100)
            PWM2.change_duty_cycle(DUTY_CYCLE*100)
            time.sleep(0.5)
    else:
        time_limit = 3 # motor stops in 5 seconds
        print("Stopping Motor 3")
        slope = -1*current_value/time_limit
        for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
            DUTY_CYCLE = round(slope* (i/2) + current_value, 2)
            print(f"{i} Duty Cycle {DUTY_CYCLE}")
            PWM1.change_duty_cycle(DUTY_CYCLE*100)
            PWM2.change_duty_cycle(DUTY_CYCLE*100)
            time.sleep(0.5)
    DUTY_CYCLE = 0
    MAG1.off()
    MAG2.off()
    print("Motors stopped")

# ULTRASONIC FUNCTIONS
def print_distance(dis):
    if board.last_operate_status == board.STA_OK:
        #print("Distance %d mm" %dis)
        print("")
    elif board.last_operate_status == board.STA_ERR_CHECKSUM:
        print("ERROR")
    elif board.last_operate_status == board.STA_ERR_SERIAL:
        print("Serial open failed!")
    elif board.last_operate_status == board.STA_ERR_CHECK_OUT_LIMIT:
        print("Above the upper limit: %d" %dis)
    elif board.last_operate_status == board.STA_ERR_CHECK_LOW_LIMIT:
        print("Below the lower limit: %d" %dis)
    elif board.last_operate_status == board.STA_ERR_DATA:
        print("No data!")
    else:
        print(board.last_operate_status)

def algormethod():
    d = 261.62 #10.3 inches -> 261.62mm
    circum = d * 3.1415
    dcrot_ratio = 25 # duty cycle / rotation/m 25 to test
    dis_moved = circum * (DUTY_CYCLE/dcrot_ratio)
    global clear_path, object_stationary, object_approaching
    clear_path = True
    object_stationary = False
    object_approaching = False

    delta = dis_moved - (dis_prev - dis_object)

    if dis_object <= 914.4:
        if -10 <= delta <= 10:
            print("Stationary Object")
            clear_path = False
            object_stationary = True
        elif delta < -10:
            print("Approaching Object")
            clear_path = False
            object_approaching = True
        elif delta > 10:
            print("Distancing Object")
            clear_path = False
            object_stationary = True

# AUTONOMOUS FUNCTIONS
######
def set_pwm_duty(val: float):
    global duty, DUTY_CYCLE
    clamped = max(0.0, min(MAX_DUTY_AUTO, round(val, 4)))
    if 0.0 < clamped < MIN_DUTY_AUTO:
        clamped = MIN_DUTY_AUTO
    duty = clamped
    DUTY_CYCLE = duty
    if duty > 0.0:
        MAG1.on()
        MAG2.on()
    else:
        MAG1.off()
        MAG2.off()
    pct = duty * 100.0
    PWM1.change_duty_cycle(pct)
    PWM2.change_duty_cycle(pct)


def update_direction(new_dir: int):
    global auto_dir
    auto_dir = new_dir
    if auto_dir == FORWARD:
        DIR1.on()
        DIR2.off()
    elif auto_dir == REVERSE:
        DIR1.off()
        DIR2.on()


def ramp_to_duty(target_value: float, duration: float | None = None):
    with motor_lock:
        start_val = duty
        end_val = max(0.0, min(MAX_DUTY_AUTO, target_value))
        if 0.0 < end_val < MIN_DUTY_AUTO:
            end_val = MIN_DUTY_AUTO

        if abs(end_val - start_val) < 1e-4:
            set_pwm_duty(end_val)
            return

        if duration is None:
            is_decel = end_val < start_val
            base_time = DECEL_DURATION if is_decel else ACCEL_DURATION
            duration = max(0.08, base_time * (abs(end_val - start_val) / MAX_DUTY_AUTO))

        steps = max(1, int(duration / RAMP_TICK))
        for s in range(1, steps + 1):
            if (stop_event.is_set() or not driving2) and end_val > 0.0:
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

        threading.Event().wait(0.10)
        update_direction(new_mode)

        if stop_event.is_set() or not driving2 or get_active_mode() != AUTO:
            set_pwm_duty(0.0)
            return

        steps = max(1, int(ACCEL_DURATION / RAMP_TICK))
        for s in range(1, steps + 1):
            set_pwm_duty(cruise_val * (s / steps))
            threading.Event().wait(RAMP_TICK)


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
    PWM1.stop()
    PWM2.stop()
    MAG1.off()
    MAG2.off()
    MAG1.close()
    MAG2.close()
######

def initialize():
    global driving, driving2, i, j, stop_event, target_speed, current_speed, max_step, loop_delay, mode_lock
    driving = True
    driving2 = True
    i = 0
    j = 0
    stop_event = threading.Event()
    mode_lock = threading.Lock()
    target_speed = 0
    current_speed = CURRENT_SPEED
    max_step = 0.009 # smaller = slower ramp time
    loop_delay = 0.0001 # 10ms per loop (100Hz)

    # Ultrasonic sensor
    global dis_prev, dis_object, clear_path, obj_appr, obj_stat, board
    board = Board()
    dis_min = 0
    dis_max = 4500
    board.set_dis_range(dis_min, dis_max)
    dis_prev = 0
    dis_object = 0
    clear_path = True
    obj_appr = False
    obj_stat = False

    # Determine position of switch
    global mode, camera_switch, mode_pin_a, mode_pin_b, GPIO_AVAILABLE
    mode = MANUAL
    try:
        camera_switch = Button(CAMERA_SWITCH_PIN, pull_up=True, bounce_time=0.05)
        mode_pin_a = Button(MODE_MANUAL_PIN, pull_up=True, bounce_time=0.05)
        mode_pin_b = Button(MODE_AUTO_PIN, pull_up=True, bounce_time=0.05)
        GPIO_AVAILABLE = True
    except Exception as e:
        print(f"GPIO init warning: {e}")
        GPIO_AVAILABLE = False

    if GPIO_AVAILABLE:
        set_active_mode(read_switch_mode())
        mode_pin_a.when_pressed = sync_mode_from_switches
        mode_pin_a.when_released = sync_mode_from_switches
        mode_pin_b.when_pressed = sync_mode_from_switches
        mode_pin_b.when_released = sync_mode_from_switches
    else:
        set_active_mode(ASSIST)

    # Initialize essential components
    global I2C_AVAILABLE, bus
    try:
        bus = smbus2.SMBus(I2C_BUS)
        bus.write_i2c_block_data(INA226_ADDR, REG_CONFIG, [0x45, 0x27])
        I2C_AVAILABLE = True
    except Exception as e:
        print(f"INA226 init warning: {e}")
        I2C_AVAILABLE = False

    # Initialize PWM signals
    global PWM1
    global PWM2
    PWM1 = HardwarePWM(pwm_channel=0, hz=18000) # GPIO12
    PWM2 = HardwarePWM(pwm_channel=1, hz=18000) # GPIO13 LEFT SIDE
    PWM1.start(0)
    PWM2.start(0)

    # Initialize DIRection signals to move forward
    global DIR1
    global DIR2
    DIR1 = DigitalOutputDevice(DIR1_PIN, initial_value=True)
    DIR2 = DigitalOutputDevice(DIR2_PIN, initial_value=False)

    # Reed Switch
    global Estop_reed
    Estop_reed = Button(REED_PIN, pull_up=True, bounce_time=0.3)
    Estop_reed.when_pressed = Reed_pressed
    Estop_reed.when_released = Reed_released

    # Bail switch
    global Estop_bail
    Estop_bail = Button(BAIL_PIN, pull_up=True, bounce_time=0.3)
    Estop_bail.when_pressed = Bail_pressed
    Estop_bail.when_released = Bail_released

    # Initialize clutch signals
    global MAG1
    global MAG2
    MAG1 = LED(MAGNET_PIN1)
    MAG2 = LED(MAGNET_PIN2)

    # MCP3008 ADC Setup for channel 0
    global spi
    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 1800000

    ### Globals & Hardware Setup
    global dist, azimuth_radians, data_lock, motor_lock, duty, auto_dir
    auto_dir = FORWARD
    dist = 0.0
    azimuth_radians = 0.0
    data_lock = threading.Lock()
    motor_lock = threading.Lock()
    duty = 0.0

# DASHBOARD FUNCTIONS
def duty_cycle_to_mph(duty_cycle: float, max_mph: float = MAX_SPEED_MPH) -> float:
    clamped_duty = max(0.0, min(100.0, float(duty_cycle)))
    return (clamped_duty / 100.0) * max_mph

def open_usb_camera(width=1280, height=720, fps=30):
    for device_path in sorted(glob.glob("/dev/video*")):
        cap = cv2.VideoCapture(device_path, cv2.CAP_V4L2)
        if not cap.isOpened():
            continue

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)

        ret, _ = cap.read()
        if ret:
            print(f"Connected to USB webcam at {device_path}")
            return cap
        cap.release()

    print("Warning: No working USB webcam found.")
    return None

class CameraWorker(QThread):
    frame_ready = Signal(QImage)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._running = True
        self._active = False
        self._cap = None

    def set_active(self, active: bool):
        self._active = active

    def run(self):
        self._cap = open_usb_camera()
        while self._running:
            if not self._active or self._cap is None or not self._cap.isOpened():
                self.msleep(50)
                continue

            ret, frame = self._cap.read()
            if not ret:
                self.msleep(30)
                continue

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            q_img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
            self.frame_ready.emit(q_img)

        if self._cap is not None and self._cap.isOpened():
            self._cap.release()

    def stop(self):
        self._running = False
        self.wait(2000)

class _ModeWorker(QThread):
    target_mode: str = ""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._running = True

    def is_mode_active(self) -> bool:
        return self._running and not self.isInterruptionRequested() and get_active_mode() == self.target_mode

    def stop(self):
        self._running = False
        self.requestInterruption()
        self.wait(2000)

class AssistThread(_ModeWorker):
    target_mode = ASSIST

    def run(self):
        global DUTY_CYCLE, dis_prev, dis_object, current_speed
        while self._running and not self.isInterruptionRequested():
            if not self.is_mode_active():
                time.sleep(0.02)
                continue

            if driving or not stop_event.is_set():
                pot_value = Read_Channel_0(0)
                target_speed = pot_value / 1023.0 - 0.52
                if abs(target_speed) < 0.03:
                    target_speed = 0.0

                diff = target_speed - current_speed
                if diff > max_step:
                    current_speed += max_step
                elif diff < -max_step:
                    current_speed -= max_step
                else:
                    current_speed = target_speed

                current_speed = max(-0.52, min(0.48, current_speed))

                max_abs_speed = 0.3 if current_speed < 0 else 0.26
                duty_cycle = abs(current_speed) / max_abs_speed
                DUTY_CYCLE = max(0.0, min(1.0, duty_cycle))

                if DUTY_CYCLE == 0.0:
                    MAG1.off()
                    MAG2.off()
                else:
                    MAG1.on()
                    MAG2.on()

                PWM1.change_duty_cycle(DUTY_CYCLE * 100)
                PWM2.change_duty_cycle(DUTY_CYCLE * 100)

                print(
                    f"pot={pot_value} target={target_speed:.3f} "
                    f"current={current_speed:.3f} duty={DUTY_CYCLE:.3f}"
                )
                time.sleep(0.01)
            else:
                MAG1.on()
                MAG2.on()
                

class AutoThread(_ModeWorker):
    target_mode = AUTO
    def __init__(self, parent=None):
        super().__init__(parent)
        self._loop = None
        self._stop_async = None
        self._server_started = False

    async def _check_ultrasonic_obstacle(self) -> bool:
        """Returns True if path is clear, False if an obstacle triggered slowdown."""
        global dis_prev, dis_object, clear_path, duty

        dis_object = await asyncio.to_thread(board.getDistance)
        print_distance(dis_object)

        if board.last_operate_status == board.STA_OK and dis_object > 0:
            if dis_prev == 0:
                dis_prev = dis_object

            algormethod()
            dis_prev = dis_object

            if not clear_path:
                print("path not clear")
                await asyncio.to_thread(Slow_down, DUTY_CYCLE)
                with motor_lock:
                    duty = 0.0
                dis_prev = 0
                return False

        return True

    async def _start_server(self):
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
        self._server_started = True

        lower_bound = MIN_DIST - BUFF_DIST
        upper_bound = MAX_DIST + BUFF_DIST

        try:
            while self._running and not self.isInterruptionRequested() and not self._stop_async.is_set():
                await asyncio.sleep(LOOP_PERIOD)

                pot_reading = driving and driving2 and not stop_event.is_set()

                if not self.is_mode_active() or not pot_reading:
                    global dis_prev
                    dis_prev = 0
                    ramp_to_duty(0.0)
                    continue

                path_ok = await self._check_ultrasonic_obstacle()
                if not path_ok:
                    continue

                with data_lock:
                    current_dist = dist

                if current_dist <= 0.0:
                    ramp_to_duty(0.0)
                    continue

                if lower_bound <= current_dist <= upper_bound:
                    ramp_to_duty(0.0)
                elif current_dist < lower_bound:
                    if auto_dir == FORWARD:
                        target = CRUISE_DUTY if duty == 0.0 else duty + DUTY_STEP
                        ramp_to_duty(target)
                    else:
                        stop_and_switch_direction(FORWARD, CRUISE_DUTY)
                elif current_dist > upper_bound:
                    if auto_dir == REVERSE:
                        target = CRUISE_DUTY if duty == 0.0 else duty + DUTY_STEP
                        ramp_to_duty(target)
                    else:
                        stop_and_switch_direction(REVERSE, CRUISE_DUTY)
        finally:
            ramp_to_duty(0.0, duration=0.25)
            if self._server_started:
                print("Shutting down GATT Server...")
                await server.stop()
                self._server_started = False

    def run(self):
        self._loop = asyncio.new_event_loop()
        self._stop_async = asyncio.Event()
        asyncio.set_event_loop(self._loop)

        while self._running and not self.isInterruptionRequested():
            if not self.is_mode_active():
                time.sleep(0.02)
                continue

            self._stop_async.clear()
            try:
                self._loop.run_until_complete(self._start_server())
            except Exception as e:
                print(f"AutoThread BLE error: {e}")
                ramp_to_duty(0.0, duration=0.25)
                time.sleep(0.2)

        try:
            pending = asyncio.all_tasks(self._loop)
            for task in pending:
                task.cancel()
            if pending:
                self._loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            self._loop.run_until_complete(self._loop.shutdown_asyncgens())
        except Exception:
            pass
        finally:
            self._loop.close()
            self._loop = None

    def stop(self):
        self._running = False
        self.requestInterruption()
        if self._loop is not None and self._stop_async is not None and not self._loop.is_closed():
            try:
                self._loop.call_soon_threadsafe(self._stop_async.set)
            except RuntimeError:
                pass
        self.wait(3000)
    # def __init__(self, parent=None):
    #     super().__init__(parent)
    #     self._loop = None
    #     self._stop_async = None
    #     self._server_started = False

    # async def _start_server(self):
    #     print("Initializing Raspberry Pi 5 Custom BLE GATT Core Server Node...")
    #     server = BlessServer(name="Pi5-GATT-Server")

    #     await server.add_new_service(SERVICE_UUID)
    #     await server.add_new_characteristic(
    #         SERVICE_UUID,
    #         CHAR_UUID,
    #         properties=GATTCharacteristicProperties.write_without_response | GATTCharacteristicProperties.write,
    #         permissions=GATTAttributePermissions.writeable,
    #         value=bytearray([0x00, 0x00, 0x00, 0x00])
    #     )

    #     server.write_request = write_request_handler
    #     print("GATT Profile Online. Advertising payload target to iOS device...")
    #     await server.start()
    #     self._server_started = True

    #     lower_bound = MIN_DIST - BUFF_DIST
    #     upper_bound = MAX_DIST + BUFF_DIST

    #     try:
    #         while self._running and not self.isInterruptionRequested() and not self._stop_async.is_set():
    #             await asyncio.sleep(LOOP_PERIOD)

    #             if not self.is_mode_active() or not driving2 or stop_event.is_set():
    #                 ramp_to_duty(0.0)
    #                 continue

    #             with data_lock:
    #                 current_dist = dist

    #             if current_dist <= 0.0:
    #                 ramp_to_duty(0.0)
    #                 continue

    #             if lower_bound <= current_dist <= upper_bound:
    #                 ramp_to_duty(0.0)
    #             elif current_dist < lower_bound:
    #                 if auto_dir == FORWARD:
    #                     target = CRUISE_DUTY if duty == 0.0 else duty + DUTY_STEP
    #                     ramp_to_duty(target)
    #                 else:
    #                     stop_and_switch_direction(FORWARD, CRUISE_DUTY)
    #             elif current_dist > upper_bound:
    #                 if auto_dir == REVERSE:
    #                     target = CRUISE_DUTY if duty == 0.0 else duty + DUTY_STEP
    #                     ramp_to_duty(target)
    #                 else:
    #                     stop_and_switch_direction(REVERSE, CRUISE_DUTY)
    #     finally:
    #         ramp_to_duty(0.0, duration=0.25)
    #         if self._server_started:
    #             print("Shutting down GATT Server...")
    #             await server.stop()
    #             self._server_started = False

    # def run(self):
    #     self._loop = asyncio.new_event_loop()
    #     self._stop_async = asyncio.Event()
    #     asyncio.set_event_loop(self._loop)

    #     while self._running and not self.isInterruptionRequested():
    #         if not self.is_mode_active():
    #             time.sleep(0.02)
    #             continue

    #         self._stop_async.clear()
    #         try:
    #             self._loop.run_until_complete(self._start_server())
    #         except Exception as e:
    #             print(f"AutoThread BLE error: {e}")
    #             ramp_to_duty(0.0, duration=0.25)
    #             time.sleep(0.2)

    #     try:
    #         pending = asyncio.all_tasks(self._loop)
    #         for task in pending:
    #             task.cancel()
    #         if pending:
    #             self._loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
    #         self._loop.run_until_complete(self._loop.shutdown_asyncgens())
    #     except Exception:
    #         pass
    #     finally:
    #         self._loop.close()
    #         self._loop = None

    # def stop(self):
    #     self._running = False
    #     self.requestInterruption()
    #     if self._loop is not None and self._stop_async is not None and not self._loop.is_closed():
    #         try:
    #             self._loop.call_soon_threadsafe(self._stop_async.set)
    #         except RuntimeError:
    #             pass
    #     self.wait(3000)

class ManualThread(_ModeWorker):
    target_mode = MANUAL

    def run(self):
        global DUTY_CYCLE, dis_prev, dis_object, current_speed
        while self._running and not self.isInterruptionRequested():
            if not self.is_mode_active():
                time.sleep(0.02)
                continue

            if not stop_event.is_set():
                MAG1.off()
                MAG2.off()
            else:
                MAG1.on()
                MAG2.on()

class Dashboard(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Pi 5 Telemetry & Vision Dashboard")
        self.setStyleSheet(
            "QMainWindow { background-color: #333333; }"
            "QFrame#Card, QStackedWidget#Card { background-color: #522D80; border-radius: 12px; border: 1px solid #F56600; }"
            "QLabel#SectionTitle { color: #FFFFFF; font-size: 13px; font-weight: bold; letter-spacing: 1px; }"
            "QLabel#BigReadout { color: #FFFFFF; font-size: 36px; font-weight: bold; }"
            "QLabel#SubReadout { color: #333333; font-size: 20px; font-weight: bold; background-color: #FFFFFF; padding: 8px 10px; border-radius: 8px; border: 1px solid #F56600; }"
            "QLabel#StandbyText { color: #FFFFFF; font-size: 18px; font-weight: bold; }"
            "QProgressBar { background-color: #333333; border-radius: 8px; height: 26px; text-align: center; color: #FFFFFF; font-weight: bold; }"
            "QProgressBar::chunk { background-color: #F56600; border-radius: 8px; }"
            "QLabel#ModeInactive { background-color: #333333; color: #FFFFFF; font-size: 17px; font-weight: bold; padding: 12px; border-radius: 8px; border: 1px solid #FFFFFF; }"
            "QLabel#ModeActive { background-color: #F56600; color: #FFFFFF; font-size: 17px; font-weight: bold; padding: 12px; border-radius: 8px; border: 1px solid #FFFFFF; }"
        )

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)
        main_layout.setContentsMargins(6, 6, 6, 6)
        main_layout.setSpacing(10)

        self.video_stack = QStackedWidget()
        self.video_stack.setObjectName("Card")
        self.video_stack.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Ignored)

        standby_label = QLabel("CAMERA STANDBY\nOpen canopy to activate live feed")
        standby_label.setAlignment(Qt.AlignCenter)
        standby_label.setObjectName("StandbyText")
        standby_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.video_stack.addWidget(standby_label)

        self.video_label = QLabel()
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setStyleSheet("background-color: #333333; border-radius: 10px;")
        self.video_label.setMinimumSize(160, 120)
        self.video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.video_label.setScaledContents(False)
        self.video_stack.addWidget(self.video_label)

        main_layout.addWidget(self.video_stack, stretch=2)

        side_panel = QVBoxLayout()
        side_panel.setSpacing(16)

        speed_card = QFrame()
        speed_card.setObjectName("Card")
        speed_layout = QVBoxLayout(speed_card)
        speed_layout.setSpacing(8)

        speed_title = QLabel("SPEED")
        speed_title.setObjectName("SectionTitle")

        self.speed_label = QLabel("--.--- MPH")
        self.speed_label.setObjectName("BigReadout")

        self.duty_label = QLabel("DUTY: --.-%")
        self.duty_label.setObjectName("SubReadout")

        speed_layout.addWidget(speed_title)
        speed_layout.addWidget(self.speed_label)
        speed_layout.addWidget(self.duty_label)
        side_panel.addWidget(speed_card)

        batt_card = QFrame()
        batt_card.setObjectName("Card")
        batt_layout = QVBoxLayout(batt_card)
        batt_layout.setSpacing(10)

        batt_title = QLabel("POWER & BATTERY")
        batt_title.setObjectName("SectionTitle")

        self.voltage_label = QLabel("--.-- V")
        self.voltage_label.setObjectName("BigReadout")

        metrics_row = QHBoxLayout()
        self.current_label = QLabel("--.-- A")
        self.current_label.setObjectName("SubReadout")
        self.power_label = QLabel("---.- W")
        self.power_label.setObjectName("SubReadout")
        metrics_row.addWidget(self.current_label)
        metrics_row.addWidget(self.power_label)

        self.battery_bar = QProgressBar()
        self.battery_bar.setRange(0, 100)
        self.battery_bar.setValue(0)
        self.battery_bar.setTextVisible(True)
        self.battery_bar.setFormat("%p%")

        batt_layout.addWidget(batt_title)
        batt_layout.addWidget(self.voltage_label)
        batt_layout.addLayout(metrics_row)
        batt_layout.addWidget(self.battery_bar)
        side_panel.addWidget(batt_card)

        mode_card = QFrame()
        mode_card.setObjectName("Card")
        mode_layout = QVBoxLayout(mode_card)
        mode_layout.setSpacing(10)

        mode_title = QLabel("SYSTEM MODE")
        mode_title.setObjectName("SectionTitle")
        mode_layout.addWidget(mode_title)

        self.mode_labels = {}
        for mode_name in ["MANUAL", "ASSIST", "AUTOMATIC"]:
            lbl = QLabel(mode_name)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setObjectName("ModeInactive")
            mode_layout.addWidget(lbl)
            self.mode_labels[mode_name] = lbl

        side_panel.addWidget(mode_card)
        main_layout.addLayout(side_panel, stretch=1)

        self.camera_worker = CameraWorker(self)
        self.camera_worker.frame_ready.connect(self.on_frame_ready)
        self.camera_worker.start()

        self.assist_worker = AssistThread(self)
        self.assist_worker.start()

        self.auto_worker = AutoThread(self)
        self.auto_worker.start()

        self.manual_worker = ManualThread(self)
        self.manual_worker.start()

        self.switch_timer = QTimer(self)
        self.switch_timer.timeout.connect(self.update_camera_state)
        self.switch_timer.start(50)

        self.telemetry_timer = QTimer(self)
        self.telemetry_timer.timeout.connect(self.update_telemetry)
        self.telemetry_timer.start(150)

        self.update_camera_state()
        self.update_telemetry()

    def get_duty_cycle(self) -> float:
        return DUTY_CYCLE * 100.0 if DUTY_CYCLE <= 1.0 else DUTY_CYCLE

    def read_ina226(self):
        if I2C_AVAILABLE:
            try:
                raw_bus = bus.read_i2c_block_data(INA226_ADDR, REG_BUS_VOLTAGE, 2)
                bus_val = (raw_bus[0] << 8) | raw_bus[1]
                voltage = bus_val * 0.00125

                raw_shunt = bus.read_i2c_block_data(INA226_ADDR, REG_SHUNT_VOLTAGE, 2)
                shunt_val = struct.unpack(">h", bytes(raw_shunt))[0]
                shunt_volts = shunt_val * 0.0000025

                current = shunt_volts / SHUNT_OHMS
                power = voltage * current
            except Exception:
                voltage, current, power = 0.0, 0.0, 0.0
        else:
            voltage, current, power = 13.20, 4.50, 59.40

        pct = int(max(0, min(100, ((voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE)) * 100)))
        return voltage, current, power, pct

    def get_mode_state(self):
        if not GPIO_AVAILABLE:
            return ASSIST
        if mode_pin_a.is_pressed and not mode_pin_b.is_pressed:
            return MANUAL
        if mode_pin_b.is_pressed and not mode_pin_a.is_pressed:
            return AUTO
        return ASSIST

    def update_camera_state(self):
        should_show = (not camera_switch.is_pressed) if GPIO_AVAILABLE else True
        self.camera_worker.set_active(should_show)
        target_index = 1 if should_show else 0
        if self.video_stack.currentIndex() != target_index:
            self.video_stack.setCurrentIndex(target_index)

    def on_frame_ready(self, q_img: QImage):
        if self.video_stack.currentIndex() != 1:
            return
        target_size = self.video_stack.contentsRect().size().boundedTo(self.video_label.size())
        if target_size.width() <= 0 or target_size.height() <= 0:
            return
        scaled_pix = QPixmap.fromImage(q_img).scaled(
            target_size,
            Qt.KeepAspectRatio,
            Qt.SmoothTransformation
        )
        self.video_label.setPixmap(scaled_pix)

    MODE_TO_LABEL = {
        MANUAL: "MANUAL",
        ASSIST: "ASSIST",
        AUTO: "AUTOMATIC",
    }

    def update_telemetry(self):
        sync_mode_from_switches()
        detected_mode = get_active_mode()
        for name, lbl in self.mode_labels.items():
            target_style = "ModeActive" if name == detected_mode else "ModeInactive"
            if lbl.objectName() != target_style:
                lbl.setObjectName(target_style)
                lbl.style().unpolish(lbl)
                lbl.style().polish(lbl)

        duty_cycle = max(0.0, min(100.0, float(self.get_duty_cycle())))
        speed_mph = duty_cycle_to_mph(duty_cycle)
        self.speed_label.setText(f"{speed_mph:.3f} MPH")
        self.duty_label.setText(f"DUTY: {duty_cycle:.1f}%")

        voltage, current, power, pct = self.read_ina226()
        self.voltage_label.setText(f"{voltage:.2f} V")
        self.current_label.setText(f"{current:.2f} A")
        self.power_label.setText(f"{power:.1f} W")
        self.battery_bar.setValue(pct)

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape:
            self.close()

    def closeEvent(self, event):
        print("\nCleaning up and exiting...")
        self.switch_timer.stop()
        self.telemetry_timer.stop()
        self.assist_worker.stop()
        self.auto_worker.stop()
        self.manual_worker.stop()
        self.camera_worker.stop()
        cleanup_hardware()
        if GPIO_AVAILABLE:
            for btn in (camera_switch, mode_pin_a, mode_pin_b, Estop_reed, Estop_bail):
                try:
                    btn.close()
                except Exception:
                    pass
        if I2C_AVAILABLE:
            try:
                bus.close()
            except Exception:
                pass
        event.accept()

if __name__ == "__main__":
    initialize()
    app = QApplication(sys.argv)
    window = Dashboard()
    signal.signal(signal.SIGINT, lambda sig, frame: window.close())
    sig_timer = QTimer()
    sig_timer.start(200)
    sig_timer.timeout.connect(lambda: None)
    window.showFullScreen()
    print("Dashboard running. Press Esc or Ctrl+C to exit.")
    exit_code = app.exec()
    try:
        spi.close()
    except Exception:
        pass
    sys.exit(exit_code)