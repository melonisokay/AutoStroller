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
DIR1_PIN = 16  # DIR control for motor 1 on pin GPIO16
DIR2_PIN = 6   # DIR control for motor 2 on pin GPIO6
MAGNET_PIN1 = 27 # PWM SIGNAL FOR M1
MAGNET_PIN2 = 18 # PWM SIGNAL FOR M2
BAIL_PIN = 17 # Bail Bar control simulated on GPIO5
STARTDUTY = 0.15

# UUID blocks correspond to Swift configurations
SERVICE_UUID = "4A98C721-1234-ABCD-EF01-9876543210AB"
CHAR_UUID    = "4A98C722-1234-ABCD-EF01-9876543210AB"

### Globals
distance = 0

# Button functions
# When the button is pressed, allowing reading from the pot
def Bail_pressed():
    global i, pot_reading
    i += 1
    pot_reading = True
    print(f"button is pressed {i}\n")

# When the button is released, throw a interrupt prevent reading of pot
def Bail_released():
    global i, pot_reading
    i+=1
    pot_reading = False
    print(f"button is released {i}\n")
    _thread.interrupt_main()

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
mode = STOPPED
duty = 0
BailBar.when_pressed = Bail_pressed
BailBar.when_released = Bail_released

# MCP3008 ADC Setup for channel 0
spi = spidev.SpiDev()
spi.open(0,0) # Open SPI bus
spi.max_speed_hz = 1800000 # recommended SPI clock frequency for range 2.7<voltage<3.3


def write_request_handler(characteristic: BlessGATTCharacteristic, data: bytearray):
    global distance
    try:
        if len(data) == 8:
            distance, azimuth_radians = struct.unpack('<ff', data)
            azimuth_degrees = azimuth_radians * (180.0 / 3.1415926535)

            print(f"Received -> Distance: {distance: .2f}m | Azimuth: {azimuth_radians: .2f} rad ({azimuth_degrees: .1f} deg)")
        else:
            print(f"Received unexpected payload length: {len(data)} bytes")

    except Exception as e:
        print(f"Error parsing inbound telemetry payload packet {e}")

async def run_server():
    global mode, duty, distance
    previous = 0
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
            await asyncio.sleep(1)
            try:
                while pot_reading: # Continuous loop
                    await asyncio.sleep(1)
                    #currDis = Read_Channel_0(0)/105 # pot testing
                    currDis = distance
                    rangeMax = 0.6096    # Distance in m
                    rangeMin = 0.2572
                    ideal = (rangeMax+rangeMin)/2
                    bufferDis = 0.0381
                    #dutyINCRE = 0.0635
                    dutyINCRE = 0.0025
                
                    print(f"Distance is {currDis}")
                    # If distance is within stop zone for FORWARD and REVERSE and if mode = STOPPED
                    if (mode == FORWARD and currDis > rangeMax-bufferDis and currDis <= rangeMax
                        or mode == REVERSE and currDis >= rangeMin and currDis < rangeMin+bufferDis
                        or mode == STOPPED):                        # Distance less than rangeMin
                        print("stop and observe")
                        # change previous distance value if starting from FORWARD and REVERSE
                        if mode != STOPPED:
                            Speed_control(duty, 0, 5)
                            previous = currDis 
                        #updatedDis = Read_Channel_0(0)/105
                        updatedDis = distance
                        if updatedDis - previous >= 1:
                            DIR1.on() # change direction
                            DIR2.on()
                            mode = REVERSE
                            duty = STARTDUTY
                            Speed_control(0, duty, 5)
                            
                        elif updatedDis - previous <= -1:
                            mode = FORWARD
                            DIR1.off()
                            DIR2.off()
                            duty = STARTDUTY
                            Speed_control(0, duty, 5)
                            #Dir1.off()
                            #Dir2.off()
                        elif updatedDis - previous < 1 and updatedDis - previous > -1:
                            mode = STOPPED
                            Speed_control(duty, 0, 5)
                        time.sleep(1)
                        print(f"mode = {mode}")
                        print("")
                    # Distance is within ideal range and does not need speed manipulated
                    elif currDis <= ideal+0.0051 and currDis >= ideal-0.0051:       # Within ideal distance +- 1
                        print("within range do nothing")                    # Keep at same duty cycle
                        time.sleep(1)
                    # Distance in upper range (forward = slower, reverse = faster)
                    elif mode == FORWARD:
                        if currDis > ideal+0.0051 and currDis <= rangeMax-bufferDis:
                            print("forward  decrease")                       # Close Distance
                            if duty != 0:
                                duty_init = duty
                                duty = duty-dutyINCRE
                                Speed_control(duty_init, duty, 5)
                        elif currDis >= rangeMin and currDis < ideal-0.0051:
                            print("forward  increase speed")
                            duty_init = duty
                            duty = duty+dutyINCRE
                            Speed_control(duty_init, duty, 5)
                        elif currDis >= rangeMax or currDis <= rangeMin:  
                            print("Exceeded Distance Range Stopping")  
                            print(currDis)   
                            Speed_control(duty, 0, 3)
                            #mode = STOPPED
                            #previous = currDis
                        time.sleep(1)
                    elif mode == REVERSE:
                        if currDis > ideal+0.0051 and currDis <= rangeMax:
                            print("reverse  increase speed")
                            duty_init = duty
                            duty = duty+dutyINCRE
                            Speed_control(duty_init, duty, 5)
                        elif currDis < ideal-0.0051 and currDis >= rangeMin+bufferDis:
                            print("reverse  decrease")
                            if duty != 0:
                                duty_init = duty
                                duty = duty-dutyINCRE
                                Speed_control(duty_init, duty, 5)
                        elif currDis >= rangeMax or currDis <= rangeMin:  # Distance greater than min and max range
                            print("Exceeded Distance Range Stopping")     # Stop Stroller within 5 second
                            print(currDis)
                            Speed_control(duty, 0, 5)
                            #mode = STOPPED
                            #previous = currDis
                        time.sleep(1)
                    # If we go outside min and max range 
                    # NOTE decide what to do with stopp outside range
                    
                    print(f"duty is {mode} {duty}")
                    
            except KeyboardInterrupt:
                print(f"interrupt caught {i}")
                i = i+1
                # PWM1.value = 0
                # PWM2.value = 0
                PWM0.start(0)
                PWM1.start(0)
                MAG15.off()
                MAG18.off()
                    
                if i >= 5:      # Prevent us from being stuck in the while loop. Could use a different signal or interrupt instead later
                    break
                continue
        spi.close()
        MAG15.close()
        MAG18.close()
            

    except asyncio.CancelledError:
        print("Shutting down GATT Server...")
    finally:
        await server.stop()

# function linear variation of speed
def Speed_control(current_value, ideal_value, time_limit):
    global duty
    slope = -1*(current_value-ideal_value)/time_limit
    for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
        duty = round(slope* (i/2) + current_value, 4)
        print(f"{i} Duty Cycle {duty}")
        #PWM0.start(duty*100)
        #PWM1.start(duty*100)
        time.sleep(0.5)

def Read_Channel_0(channel):
    adc = spi.xfer2([1,(8+channel)<<4,0])
    Potdata = ((adc[1]&3) << 8) + adc[2]
    return Potdata


if __name__ == "__main__":
    asyncio.run(run_server())
