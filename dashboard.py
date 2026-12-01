import sys
import glob
import struct
import signal
import cv2

from PySide6.QtCore import Qt, QTimer, QThread, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QProgressBar, QFrame, QStackedWidget
)

CAMERA_SWITCH_PIN = 5
MODE_PIN_MANUAL = 19
MODE_PIN_AUTO = 20

I2C_BUS = 1
INA226_ADDR = 0x40
SHUNT_OHMS = 0.002

MIN_VOLTAGE = 11.54
MAX_VOLTAGE = 13.6

# Speed mapping (0-100% duty cycle -> 0 to MAX_SPEED_MPH)
MAX_SPEED_MPH = 3.27272
DEFAULT_DUTY_CYCLE = 50

REG_CONFIG = 0x00
REG_SHUNT_VOLTAGE = 0x01
REG_BUS_VOLTAGE = 0x02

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
        main_layout.setContentsMargins(16, 16, 16, 16)
        main_layout.setSpacing(16)

        self.video_stack = QStackedWidget()
        self.video_stack.setObjectName("Card")

        standby_label = QLabel("CAMERA STANDBY\nOpen canopy to activate live feed")
        standby_label.setAlignment(Qt.AlignCenter)
        standby_label.setObjectName("StandbyText")
        self.video_stack.addWidget(standby_label)

        self.video_label = QLabel()
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setStyleSheet("background-color: #333333; border-radius: 10px;")
        self.video_label.setMinimumSize(320, 240)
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

        self.switch_timer = QTimer(self)
        self.switch_timer.timeout.connect(self.update_camera_state)
        self.switch_timer.start(50)

        self.telemetry_timer = QTimer(self)
        self.telemetry_timer.timeout.connect(self.update_telemetry)
        self.telemetry_timer.start(150)

        self.update_camera_state()
        self.update_telemetry()

    def get_duty_cycle(self) -> float:
        # Replace this with your live duty cycle source (0.0 to 100.0)
        return DEFAULT_DUTY_CYCLE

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
        scaled_pix = QPixmap.fromImage(q_img).scaled(
            self.video_label.size(),
            Qt.KeepAspectRatio,
            Qt.SmoothTransformation
        )
        self.video_label.setPixmap(scaled_pix)

    def update_telemetry(self):
        current_mode = self.get_mode_state()
        for name, lbl in self.mode_labels.items():
            target_style = "ModeActive" if name == current_mode else "ModeInactive"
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
    sys.exit(app.exec())