# ECE 4960
# Motor control
# Samuel Gue, Lydia Heath, Gabriel Ruiz, Marilyn Turner, Sabrina Weng

from DFRobot_RaspberryPi_A02YYUW import DFRobot_A02_Distance as Board
from rpi_hardware_pwm import HardwarePWM
from gpiozero import DigitalOutputDevice, Button, MCP3008, LED
from time import sleep
import time
import signal
import _thread
import threading
import spidev

###################### MACROS ######################
DIR1_PIN = 16  # DIR control for motor 1 on pin GPIO16
DIR2_PIN = 6   # DIR control for motor 2 on pin GPIO6
BAIL_PIN = 24 # Bail Bar control simulated on GPIO5
#REED_PIN = 17 # Bail bar control simulated on GPI017
DUTY_CYCLE = 0
MAGNET_PIN1 = 27 # PWM SIGNAL FOR M1
MAGNET_PIN2 = 18 # PWM SIGNAL FOR M2

###################### CODE ######################

# Ultrasonic Sensor
board = Board()

# MCP3008 ADC Setup for channel 0
spi = spidev.SpiDev()
spi.open(0,0) # Open SPI bus
spi.max_speed_hz = 1800000 # recommended SPI clock frequency for range 2.7<voltage<3.3

# MD30C R2 SETUP
PWM0 = HardwarePWM(pwm_channel=0, hz=18000) # GPIO12
PWM1 = HardwarePWM(pwm_channel=1, hz=18000) # GPIO13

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


# POTENTIOMETER FUNCTIONS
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
# When the button is released, throw a interrupt prevent reading of pot
def Bail_released():
    global i, pot_reading
    i+=1
    pot_reading = False
    print(f"button is released {i}\n")
    _thread.interrupt_main()

# MOTOR FUNCTIONS
# Utilizes current value and linear equation to step down motor speed in 10 steps
def Slow_down(current_value):
    global DUTY_CYCLE
    if (not clear_path) and object_approaching:
        time_limit = 2 # motor stops in 2.5 seconds
        print("Stopping Motor 2")
        slope = -1*current_value/time_limit
        for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
                duty_cycle = round(slope* (i/2) + current_value, 2)
                print(f"{i} Duty Cycle {duty_cycle}")
                PWM0.start(duty_cycle*100)
                PWM1.start(duty_cycle*100)
                time.sleep(0.5)
    else:
        time_limit = 3 # motor stops in 5 seconds
        print("Stopping Motor 3")
        slope = -1*current_value/time_limit
        for i in range(1, 2*time_limit+1):          # cycles along decreasing linear equation
                duty_cycle = round(slope* (i/2) + current_value, 2)
                print(f"{i} Duty Cycle {duty_cycle}")
                PWM0.start(duty_cycle*100)
                PWM1.start(duty_cycle*100)
                time.sleep(0.5)
    DUTY_CYCLE = 0
    current_speed = 0.28
    MAG15.off()
    MAG18.off()
    print("Motors stopped")

# def StopMotors():
#     PWM0.stop()
#     PWM1.stop()
#     MAG15.off()
#     MAG18.off()
#     print("Motors stopped")

# ULTRASONIC FUNCTIONS
# function if mathematical methods are used to determine stationary and moving objects
# Required to determine diameter of wheel(d) and ratio factor = duty cycle/rotation(rpm)
def print_distance(dis):
    if board.last_operate_status == board.STA_OK:
        print("Distance %d mm" %dis)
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

    if (dis_moved - (dis_prev-dis_object)) <= 10 and (dis_moved - (dis_prev-dis_object)) >= -10:
        print("Stationary Object")
        if dis_object <= 914.4:
            # if object closer than 3 feet
            clear_path = False
            object_stationary = True
            object_approaching = False
    elif (dis_moved - (dis_prev-dis_object)) < -10:
        print("Approaching Object")
        if dis_object <= 914.4:
            # if object closer than 3 feet
            clear_path = False
            object_stationary = False
            object_approaching = True
    elif (dis_moved - (dis_prev-dis_object)) > 10:
        print("Distancing Object")
        if dis_object <= 914.4:
            # if object closer than 3 feet
            clear_path = False
            object_stationary = True # Logic for distancing object will be the same as stationary
            object_approaching = False

    #print(f"calculated distance: {dis_moved}")
    #print(f"previous distance: {dis_prev} current distance: {dis_object}")

BailBar.when_pressed = Bail_pressed
BailBar.when_released = Bail_released
#ReedSwitch.when_pressed = Bail_pressed
#ReedSwitch.when_released = Bail_released

filtered_val = 0
current_speed = 0.28
target_speed = 0
alpha = 0.3       # 0.05 = smooth, 0.3 = faster response
exponent = 2      # gentle, 3 would be very fine low-end controler
max_step = 0.0025 # smaller = slower ramp time
loop_delay = 0.0001 # 10ms per loop (100Hz)
prev_duty_cycle = 0
dis_min = 0       # 0mm minimum distance for ultrasonic sensor
dis_max = 4500    # 4500mm maximum distance for ultrasonic sensor
board.set_dis_range(dis_min, dis_max) # Set distance for ultrasonic sensor
dis_prev = 0      # initialize previous distance for ultrasonic sensor
clear_path = True
object_approaching = False
object_stationary = False

# MAIN OPERATING LOOP
while True:
    try:
        while pot_reading:  # Selected with Bail_pressed to read pot
            # Added code if you want clutch to disengage when bailbar is released ****
            # else:
            #     print("mag on")
            #     MAG15.on()
            #     MAG18.on()
            # ******************************************************************
            dis_object = board.getDistance()
            if dis_prev == 0:
                dis_prev = dis_object
            print_distance(dis_object)
            algormethod() # determine if stationary or appproaching object is within range
            if clear_path == False:
                print("path not clear")
                Slow_down(DUTY_CYCLE)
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
                    # MAG15.off()
                    # MAG18.off()
                    # PWM0.start(0)
                    # PWM1.start(0)
                if DUTY_CYCLE > 0.1:
                    # Uncomment for Gabe's code
                    print("duty cycle > 0.1")
                    MAG15.on()
                    MAG18.on()
                    PWM0.start(DUTY_CYCLE*100) # Send Hardware PWM to motors
                    PWM1.start(DUTY_CYCLE*100)
                    # prev_duty_cycle = DUTY_CYCLE
                    time.sleep(loop_delay)
                # elif DUTY_CYCLE < prev_duty_cycle:
                #     # StopMotors()
                #     Slow_down(DUTY_CYCLE)
                print(f"current speed {current_speed} duty cycle: {DUTY_CYCLE}")
    except KeyboardInterrupt:
        print("interrupt caught")
        # StopMotors()
        Slow_down(DUTY_CYCLE)   # Button was released and motor slows down
        
        # PWM1.value = 0
        # PWM2.value = 0
        # DUTY_CYCLE = DUTY_CYCLE/2
        # PWM0.start(DUTY_CYCLE)
        # PWM1.start(DUTY_CYCLE)
        # time.sleep(1)
            

        if i >= 20:      # Prevent us from being stuck in the while loop. Could use a different signal or interrupt instead later
            break
        continue

spi.close()
signal.pause()
MAG15.close()
MAG18.close()



