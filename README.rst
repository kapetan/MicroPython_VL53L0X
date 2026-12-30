MicroPython VL53L0X
===================

MicroPython driver for the VL53L0X distance sensor.

Forked from `Adafruit CircuitPython VL53L0X <https://github.com/adafruit/Adafruit_CircuitPython_VL53L0X>`_ and modified to work with MicroPython 1.12.

Usage
=====

.. code-block:: python

    import machine
    import vl53l0x

    # Initialize I2C bus and sensor.
    i2c = machine.I2C(1, freq = 400000)
    vl53 = vl53l0x.VL53L0X(i2c)

    # Optionally set the timing budget. A timing budget of 20 milliseconds
    # results in faster but less accurate measurements.
    # For more accuracy set the timing budget to 200 milliseconds.
    # The default is around 33 milliseconds.
    vl53.measurement_timing_budget = 20000 # microseconds

    # Optionally start continuous measurement mode.
    vl53.start_continuous()

    while True:
        print("Range: {0}mm".format(vl53.range))
        time.sleep(1)

Interrupts
==========

The sensor's GPIO1 pin can signal every new measurement (the default), or only
measurements that cross a threshold. The pin is active low, unless you ask otherwise.

.. code-block:: python

    import machine
    import vl53l0x

    triggered = False

    def on_gpio1(pin):
        global triggered
        triggered = True

    # Whichever pin the sensor's GPIO1 is connected to
    gpio1 = machine.Pin(17, machine.Pin.IN, machine.Pin.PULL_UP)
    gpio1.irq(trigger=machine.Pin.IRQ_FALLING, handler=on_gpio1)

    i2c = machine.I2C(1, freq=400000)
    vl53 = vl53l0x.VL53L0X(i2c)

    # Interrupt when something is closer than 200mm
    vl53.set_thresholds(200, 400)
    vl53.set_gpio_config(vl53l0x.GpioConfig.CROSSED_LOW)
    triggered = False  # setting up the sensor can trigger the pin
    vl53.start_continuous()

    while True:
        if triggered:
            triggered = False
            print("Range: {0}mm".format(vl53.range))

The modes are ``MEASURE_READY``, ``CROSSED_LOW`` (closer than the low threshold),
``CROSSED_HIGH`` (further than the high threshold), ``CROSSED_OUT`` (either) and ``OFF``.

* Reading the range releases the pin, so you'll get another interrupt for each new
  measurement that's still past the threshold.
* With ``MEASURE_READY``, ``range`` waits for a new measurement in continuous mode. In the
  other modes the sensor has no flag for that, so ``range`` returns the latest one.
* The sensor can only compare ranges up to about 254mm reliably. ST documents this in
  `UM2039 <https://www.st.com/resource/en/user_manual/dm00279088.pdf>`_, section 6.8.
  ``CROSSED_LOW`` works with thresholds up to 254mm. ``CROSSED_HIGH`` and ``CROSSED_OUT``
  can miss anything further away than that, whatever the threshold. For longer ranges, use
  ``MEASURE_READY`` and compare the range yourself.

Build
=====

Build **.mpy** files locally:

.. code-block:: shell

    make virtual
    $(make virtual-activate)
    make requirements-install
    make build

Usage Examples
==============

* `examples/vl53l0x_simpletest.py <https://github.com/kapetan/MicroPython_VL53L0X/blob/master/examples/vl53l0x_simpletest.py>`_: print the range every second
* `examples/vl53l0x_interrupt.py <examples/vl53l0x_interrupt.py>`_: interrupt when something is close
