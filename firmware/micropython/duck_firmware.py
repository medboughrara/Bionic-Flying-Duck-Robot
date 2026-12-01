"""
Bionic Flying Duck Robot - MicroPython Test Script for ESP32
Controls Brushless Flapping Motor and Empennage Servos.
"""

from machine import Pin, PWM, ADC
import time

# Pin setup
esc = PWM(Pin(16), freq=50)       # 50 Hz PWM
srv_elev = PWM(Pin(17), freq=50)
srv_rudd = PWM(Pin(18), freq=50)
hall = Pin(19, Pin.IN, Pin.PULL_UP)
adc = ADC(Pin(34))
adc.atten(ADC.ATTN_11DB)           # 0 - 3.3V range

led_arm = Pin(2, Pin.OUT)
led_flap = Pin(4, Pin.OUT)
led_warn = Pin(5, Pin.OUT)

def us_to_duty(us):
    # 20ms period = 20000us -> 1023 max duty (10-bit)
    return int((us / 20000) * 1023)

def arm_esc():
    print("Arming ESC with stop pulse (1000us)...")
    esc.duty(us_to_duty(1000))
    led_arm.value(1)
    time.sleep(2)
    print("ESC Armed and Ready!")

def flap_cruise():
    print("Flapping at 5.5 Hz cruise speed...")
    esc.duty(us_to_duty(1650))
    led_flap.value(1)

def stop_flight():
    print("Stopping motors...")
    esc.duty(us_to_duty(1000))
    led_arm.value(0)
    led_flap.value(0)

def set_pitch_trim(deg):
    # deg: 60 to 120 (94 is neutral)
    us = 1000 + int((deg / 180.0) * 1000)
    srv_elev.duty(us_to_duty(us))

def read_battery():
    val = adc.read()
    v_pin = (val / 4095.0) * 3.3
    return v_pin * 4.0 # 30k/10k divider

if __name__ == "__main__":
    print("Duck Flight Controller Initialized.")
    arm_esc()
    set_pitch_trim(94)
    print("Battery Voltage:", read_battery(), "V")
