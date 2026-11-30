from rpi_hardware_pwm import HardwarePWM
from gpiozero import DigitalOutputDevice, Button, MCP3008, LED
from time import sleep
import time
import signal
import _thread
import threading
import spidev
import sys
import asyncio
import struct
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
MIN_DIST = 0.4572
MAX_DIST = 0.6096
BUFF_DIST = 0.02

# Duty cycle bounds (0.0 to 1.0) and step sizes
CRUISE_DUTY = 0.18
MIN_DUTY = 0.08
MAX_DUTY = 0.45
DUTY_STEP = 0.02
MOTION_DEADBAND_M = 0.015  # Minimum distance change (m) to register motion
SLEEP = 0.15

# UUID blocks correspond to Swift configurations
SERVICE_UUID = "4A98C721-1234-ABCD-EF01-9876543210AB"
CHAR_UUID    = "4A98C722-1234-ABCD-EF01-9876543210AB"

### Globals
dist = 0
i = 0

# Button functions
# When the button is pressed, allowing reading from the pot
def Bail_pressed():
    global i, pot_reading
    i += 1
    pot_reading = True
    print(f"button is pressed {i}\n")
    stop_event.clear()

# When the button is released, throw a interrupt prevent reading of pot
def Bail_released():
    global i, pot_reading
    i += 1
    pot_reading = False
    print(f"button is released {i}\n")
    #_thread.interrupt_main()
    stop_event.set()
    Speed_control(duty, 0, 2)

stop_event = threading.Event()
BailBar = Button(BAIL_PIN, pull_up = True, bounce_time = 0.3)
PWM0 = HardwarePWM(pwm_channel=0, hz=18000) # GPIO12
PWM1 = HardwarePWM(pwm_channel=1, hz=18000) # GPIO13
MAG15 = LED(MAGNET_PIN1)
MAG18 = LED(MAGNET_PIN2)
MAG15.on()
MAG18.on()
# NOTE: DIR off = clockwise, DIR on = couter-clockwise
DIR1 = DigitalOutputDevice(DIR1_PIN, initial_value=True) # initially off
DIR2 = DigitalOutputDevice(DIR2_PIN)

pot_reading = True
mode = FORWARD
duty = 0
BailBar.when_pressed = Bail_pressed
BailBar.when_released = Bail_released

# MCP3008 ADC Setup for channel 0
spi = spidev.SpiDev()
spi.open(0,0) # Open SPI bus
spi.max_speed_hz = 1800000 # recommended SPI clock frequency for range 2.7<voltage<3.3


def write_request_handler(characteristic: BlessGATTCharacteristic, data: bytearray):
    global dist
    try:
        if len(data) == 8:
            dist, azimuth_radians = struct.unpack('<ff', data)
            azimuth_degrees = azimuth_radians * (180.0 / 3.1415926535)

            print(f"Received -> Distance: {dist: .2f}m | Azimuth: {azimuth_radians: .2f} rad ({azimuth_degrees: .1f} deg)")
        else:
            print(f"Received unexpected payload length: {len(data)} bytes")

    except Exception as e:
        print(f"Error parsing inbound telemetry payload packet {e}")

async def run_server():
    global mode, duty, dist
    prev = 0.0
    print("Initializing Raspberry Pi 5 Custom BLE GATT Core Server Node...")
    
    # Initialize the bless server with a name visible to your iOS app
    server = BlessServer(name="Pi5-GATT-Server")
    
    # Register endpoints using bless syntax
    await server.add_new_service(SERVICE_UUID)
    await server.add_new_characteristic(
        SERVICE_UUID, 
        CHAR_UUID, 
        properties=GATTCharacteristicProperties.write_without_response | GATTCharacteristicProperties.write, 
        permissions=GATTAttributePermissions.writeable,
        value=bytearray([0x00, 0x00, 0x00, 0x00])
    )
    
    # Bind your callback function to execute whenever the iOS app writes data
    server.write_request = write_request_handler
    
    print("GATT Profile Online. Advertising payload target to iOS device...")
    await server.start()
    
    # Continuous loop keeping the peripheral stack active
    try:
        while True:
            try:
                while (pot_reading and (not stop_event.is_set())) : # Continuous loop
                    await asyncio.sleep(SLEEP)
    
                    print(f"Distance is {dist}")

                    if (dist == 0):
                        # stop motors until we are reading distance
                        Speed_control(duty, 0, 2)
                    elif ((dist - prev <= BUFF_DIST) and (dist - prev >= -BUFF_DIST)):
                        # stop motors, phone not moving
                        Speed_control(duty, 0, 2)
                    elif (dist < MIN_DIST):
                        if (mode == FORWARD):
                            if (duty == 0):
                                # start moving
                                Speed_control(duty, CRUISE_DUTY, 2)
                            else:
                                # increase duty cycle by one step
                                Speed_control(duty, duty + DUTY_STEP, 1)
                        else: # mode = REVERSE
                            # stop motors
                            Speed_control(duty, 0, 2)

                            # switch direction of motors
                            mode = FORWARD
                            Update_direction()

                            # set duty cycle to cruise 
                            Speed_control(duty, CRUISE_DUTY, 2)
                    elif (dist > MAX_DIST):
                        if (mode == FORWARD):
                            # stop motors
                            Speed_control(duty, 0, 2)

                            # switch direction of motors
                            mode = REVERSE
                            Update_direction()

                            # set duty cycle to cruise
                            Speed_control(duty, CRUISE_DUTY, 2)
                        else: # mode = REVERSE
                            # increase duty cycle by one step
                            Speed_control(duty, duty + DUTY_STEP, 1)
                        time.sleep(SLEEP)
                    
                    print(f"duty is {mode} {duty}")
                    prev = dist
                    
            except KeyboardInterrupt:
                global i
                print(f"interrupt caught {i}")
                i = i+1
                PWM0.start(0)
                PWM1.start(0)
                MAG15.off()
                MAG18.off()
                    
                if i >= 5:
                    break
                continue
        spi.close()
        MAG15.close()
        MAG18.close()
            

    except asyncio.CancelledError:
        print("Shutting down GATT Server...")
        PWM0.start(0)
        PWM1.start(0)
        MAG15.off()
        MAG18.off()
        MAG15.close()
        MAG18.close()
    finally:
        await server.stop()

# function linear variation of speed
def Speed_control(current_value, ideal_value, time_limit):
    global duty

    if (stop_event.is_set()):
        slope = -1*(current_value-0)/time_limit
        for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
            duty = round(slope* (i/2) + current_value, 4)
            target = max(0, min(MAX_DUTY, duty))
            print(f"{i} Duty Cycle {target}")
            PWM0.start(target*100)
            PWM1.start(target*100)
            time.sleep(SLEEP)
    else:
        slope = -1*(current_value-ideal_value)/time_limit
        for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
            duty = round(slope* (i/2) + current_value, 4)
            target = max(0, min(MAX_DUTY, duty))
            print(f"{i} Duty Cycle {target}")
            PWM0.start(target*100)
            PWM1.start(target*100)
            time.sleep(SLEEP)

# Updates direction of motors based on current mode
def Update_direction():
    if (mode == FORWARD):
        DIR1.on()
        DIR2.off()
    else: # mode = REVERSE
        DIR1.off()
        DIR2.on()

def Read_Channel_0(channel):
    adc = spi.xfer2([1,(8+channel)<<4,0])
    Potdata = ((adc[1]&3) << 8) + adc[2]
    return Potdata


if __name__ == "__main__":
    asyncio.run(run_server())