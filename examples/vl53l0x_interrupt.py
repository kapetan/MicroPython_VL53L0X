# Interrupt demo of the VL53L0X distance sensor.
# Will print the range when something is closer than 200mm.
# Connect the sensor's GPIO1 pin to GPIO1_PIN.
import time
import machine
import vl53l0x

GPIO1_PIN = 17

triggered = False


def on_gpio1(_pin):
    # Don't use I2C in here, just make a note for the main loop.
    global triggered
    triggered = True


gpio1 = machine.Pin(GPIO1_PIN, machine.Pin.IN, machine.Pin.PULL_UP)
gpio1.irq(trigger=machine.Pin.IRQ_FALLING, handler=on_gpio1)

# Initialize I2C bus and sensor.
i2c = machine.I2C(1, freq = 400000)
vl53 = vl53l0x.VL53L0X(i2c)

vl53.set_thresholds(200, 400)
vl53.set_gpio_config(vl53l0x.GpioConfig.CROSSED_LOW)
triggered = False  # setting up the sensor can trigger the pin
vl53.start_continuous()

# The interrupt repeats for each new measurement, as long as something is close.
while True:
    if triggered:
        triggered = False
        # Reading the range also releases the pin, ready for the next interrupt.
        print("Range: {0}mm".format(vl53.range))
    time.sleep_ms(1)
