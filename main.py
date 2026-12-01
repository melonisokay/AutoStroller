# ECE 4960
# Team 7: AutoStroller 
# Sam Gue, Lydia Heath, Gabriel Ruiz, Marilyn Turner, and Sabrina Weng
#
# This python script contains the software necessary for AutoStroller functionality.
#
# to run: python main.py

import time
import signal
import threading
import spidev
import sys
import glob
import cv2
import asyncio
import struct
from bless import BlessServer, BlessGATTCharacteristic, GATTCharacteristicProperties, GATTAttributePermissions
from rpi_hardware_pwm import HardwarePWM
from gpiozero import DigitalOutputDevice, Button, MCP3008, LED
from time import sleep
from enum import Enum
from DFRobot_RaspberryPi_A02YYUW import DFRobot_A02_Distance as Board
from PySide6.QtCore import Qt, QTimer, QThread, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QProgressBar, QFrame, QStackedWidget, QSizePolicy
)


###################### Macros ######################
CAMERA_SWITCH_PIN = 5 # Camera enable pin on GPIO5
MODE_PIN_MANUAL = 19 # Mode switch pin for manual mode on GPIO19
MODE_PIN_AUTO = 20 # Mode switch pin for automatic mode on GPIO20
BAIL_PIN = 24 # Bail Bar switch for GPIO24
MAGNET_PIN1 = 27 # PWM SIGNAL FOR M1
MAGNET_PIN2 = 18 # PWM SIGNAL FOR M2
DIR1_PIN = 16     # DIR control for motor 1 on GPIO16
DIR2_PIN = 6      # DIR control for motor 2 on GPIO6
REED_PIN = 17 # Reed switch for GPIO17
DUTY_CYCLE = 0 # Duty cycle for PWM control (0.0 to 1.0)
FORWARD = 1 # Autonomous mode forward direction
REVERSE = 2 # Autonomous mode reverse direction
STOPPED = 3 # Autonomous mode stopped
I2C_BUS = 1 # I2C bus number for INA226
INA226_ADDR = 0x40 # INA226 I2C address
SHUNT_OHMS = 0.002 # Shunt resistor value in ohms
MIN_VOLTAGE = 10.0 # Minimum voltage threshold for battery
MAX_VOLTAGE = 13.34 # Maximum voltage threshold for battery
# Speed mapping (0-100% duty cycle -> 0 to MAX_SPEED_MPH)
MAX_SPEED_MPH = 3.27272
REG_CONFIG = 0x00 # Configuration register for INA226
REG_SHUNT_VOLTAGE = 0x01 # Shunt voltage register for INA226
REG_BUS_VOLTAGE = 0x02 # Bus voltage register for INA226


###################### Globals ######################
# Ultrasonic Sensor
board = Board()

# MCP3008 ADC Setup for channel 0
spi = spidev.SpiDev()
spi.open(0,0) # Open SPI bus
spi.max_speed_hz = 1800000 # recommended SPI clock frequency for range 2.7<voltage<3.3

# MD30C R2 SETUP
PWM0 = HardwarePWM(pwm_channel=0, hz=18000) # GPIO12
PWM1 = HardwarePWM(pwm_channel=1, hz=18000) # GPIO13 LEFT SIDE

# NOTE: DIR off = clockwise, DIR on = couter-clockwise
DIR1 = DigitalOutputDevice(DIR1_PIN, initial_value=True) # initially off
DIR2 = DigitalOutputDevice(DIR2_PIN)

# MDD10A SETUP
MAG15 = LED(MAGNET_PIN1)
MAG18 = LED(MAGNET_PIN2)

# NOTE: Button is pulled high by default through internal pull-up resistor on pi
#       Connect other side to ground. See website linked in research sources for more info 
BailBar = Button(BAIL_PIN, pull_up = True, bounce_time = 0.3)
#ReedSwitch = Button(REED_PIN, pull_up = True, bounce_time = 0.3)
# Pot = MCP3008(channel = 0, device = 0)

i = 0   
running_code = False
pot_reading = False
clear_path = True
object_approaching = False
object_stationary = False
current_speed = 0.28

mode_lock = threading.Lock()
current_mode = "ASSIST"
stop_assist_event = threading.Event()


###################### Code ######################

# main(): Determines and executes the correct main operating loop for mode of the 
#         stroller.
#
# parameters: none
# returns: none
# 
# note: none
try:
    from gpiozero import Button
    camera_switch = Button(CAMERA_SWITCH_PIN, pull_up=True, bounce_time=0.05)
    mode_pin_a = Button(MODE_PIN_MANUAL, pull_up=True, bounce_time=0.05)
    mode_pin_b = Button(MODE_PIN_AUTO, pull_up=True, bounce_time=0.05)
    GPIO_AVAILABLE = True
except Exception as e:
    print(f"GPIO init warning: {e}")
    GPIO_AVAILABLE = False

try:
    import smbus2
    bus = smbus2.SMBus(I2C_BUS)
    bus.write_i2c_block_data(INA226_ADDR, REG_CONFIG, [0x45, 0x27])
    I2C_AVAILABLE = True
except Exception as e:
    print(f"INA226 init warning: {e}")
    I2C_AVAILABLE = False

# Used for GUI
def set_active_mode(new_mode: str):
    global current_mode
    with mode_lock:
        current_mode = new_mode

# Used for GUI
def get_active_mode() -> str:
    with mode_lock:
        return current_mode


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

# Gets the value of the potentiometer
def Read_Channel_0(channel):
    adc = spi.xfer2([1,(8+channel)<<4,0])
    Potdata = ((adc[1]&3) << 8) + adc[2]
    return Potdata

# BUTTON FUNCTIONS
# When the button is pressed, allowing reading from the pot
def Bail_pressed():
    global i, pot_reading
    i += 1
    pot_reading = True
    print(f"button is pressed {i}\n")

# When the button is released, stop reading of pot
def Bail_released():
    global i, pot_reading
    i += 1
    pot_reading = False
    print(f"button is released {i}\n")

# MOTOR FUNCTIONS
# Utilizes current value and linear equation to step down motor speed in 10 steps
def Slow_down(current_value):
    global DUTY_CYCLE, current_speed
    if (not clear_path) and object_approaching:
        time_limit = 2 # motor stops in specified number of seconds
        print("Stopping Motor 2")
        slope = -1*current_value/time_limit
        for step in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
            if stop_assist_event.is_set():
                break
            DUTY_CYCLE = round(slope * (step/2) + current_value, 2)
            print(f"{step} Duty Cycle {DUTY_CYCLE}")
            PWM0.start(DUTY_CYCLE*100)
            PWM1.start(DUTY_CYCLE*100)
            time.sleep(0.5)
    else:
        time_limit = 3 # motor stops in specified number of seconds
        print("Stopping Motor 3")
        slope = -1*current_value/time_limit
        for step in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
            if stop_assist_event.is_set():
                break
            DUTY_CYCLE = round(slope * (step/2) + current_value, 2)
            print(f"{step} Duty Cycle {DUTY_CYCLE}")
            PWM0.start(DUTY_CYCLE*100)
            PWM1.start(DUTY_CYCLE*100)
            time.sleep(0.5)
    DUTY_CYCLE = 0
    current_speed = 0.28
    MAG15.off()
    MAG18.off()
    PWM0.start(DUTY_CYCLE)
    PWM1.start(DUTY_CYCLE)
    print("Motors stopped")


# ULTRASONIC FUNCTIONS

# function if mathematical methods are used to determine stationary and moving objects
# Required to determine diameter of wheel(d) and ratio factor = duty cycle/rotation(rpm)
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

def algormethod(dis_object, dis_prev):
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


class AssistThread(QThread):
    def run(self):
        global DUTY_CYCLE, current_speed, clear_path, object_approaching, object_stationary, pot_reading

        BailBar.when_pressed = Bail_pressed
        BailBar.when_released = Bail_released

        filtered_val = 0
        current_speed = 0.28
        target_speed = 0
        alpha = 0.3       # 0.05 = smooth, 0.3 = faster response
        exponent = 2      # gentle, 3 would be very fine low-end controler
        max_step = 0.0025 # smaller = slower ramp time
        loop_delay = 0.01 # 10ms per loop (100Hz)
        prev_duty_cycle = 0
        dis_min = 0       # 0mm minimum distance for ultrasonic sensor
        dis_max = 4500    # 4500mm maximum distance for ultrasonic sensor
        board.set_dis_range(dis_min, dis_max) # Set distance for ultrasonic sensor
        dis_prev = 0      # initialize previous distance for ultrasonic sensor
        clear_path = True
        object_approaching = False
        object_stationary = False
        was_pot_reading = False

        while not stop_assist_event.is_set():
            if get_active_mode() != "ASSIST":
                if DUTY_CYCLE != 0:
                    DUTY_CYCLE = 0
                    MAG15.off()
                    MAG18.off()
                time.sleep(0.05)
                continue

            if was_pot_reading and not pot_reading and DUTY_CYCLE > 0:
                print("interrupt caught")
                Slow_down(DUTY_CYCLE)
                dis_prev = 0
            was_pot_reading = pot_reading

            if not pot_reading:
                time.sleep(0.02)
                continue
                
            else:
                dutycyclevalue = Read_Channel_0(0)
                filtered_val = (alpha * dutycyclevalue) + ((1.0 - alpha) * filtered_val)
                target_speed = (filtered_val/1023) ** exponent
                diff = target_speed - current_speed
                if dutycyclevalue < 548:
                    current_speed = 0.28
                    DUTY_CYCLE = 0
                    target_speed = 0
                    print("mag off")
                    MAG15.off()
                    MAG18.off()
                if diff > max_step:
                    current_speed += max_step
                elif diff < -max_step:
                    current_speed -= max_step
                else:
                    current_speed = target_speed
                DUTY_CYCLE = ((int(current_speed*1023) - 281)/138)/2
                if DUTY_CYCLE < 0.1:
                    print("duty < 0.1")
                    DUTY_CYCLE = 0
                if DUTY_CYCLE > 0.1:
                    print("duty cycle > 0.1")
                    MAG15.on()
                    MAG18.on()
                    PWM0.start(DUTY_CYCLE*100) # Send Hardware PWM to motors
                    PWM1.start(DUTY_CYCLE*100)
                    prev_duty_cycle = DUTY_CYCLE
                    time.sleep(loop_delay)
                    print(f"duty cycle: {DUTY_CYCLE}")

        DUTY_CYCLE = 0
        MAG15.off()
        MAG18.off()

    def stop(self):
        stop_assist_event.set()
        self.wait(2000)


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
            return "ASSIST"
        if mode_pin_a.is_pressed and not mode_pin_b.is_pressed:
            return "MANUAL"
        if mode_pin_b.is_pressed and not mode_pin_a.is_pressed:
            return "AUTOMATIC"
        return "ASSIST"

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

    def update_telemetry(self):
        detected_mode = self.get_mode_state()
        set_active_mode(detected_mode)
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
        self.camera_worker.stop()
        if GPIO_AVAILABLE:
            for btn in (camera_switch, mode_pin_a, mode_pin_b):
                btn.close()
        if I2C_AVAILABLE:
            bus.close()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = Dashboard()

    signal.signal(signal.SIGINT, lambda sig, frame: window.close())
    sig_timer = QTimer()
    sig_timer.start(200)
    sig_timer.timeout.connect(lambda: None)

    window.showFullScreen()
    print("Dashboard running. Press Esc or Ctrl+C to exit.")
    exit_code = app.exec()
    spi.close()
    MAG15.close()
    MAG18.close()
    sys.exit(exit_code)