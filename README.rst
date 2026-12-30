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
* Set the mode and thresholds before ``start_continuous()``. To change them, stop and start
  again.
* Ranges above 254mm need a patch, see below.

Interrupts above 254mm
----------------------

The sensor can't reliably compare ranges above 254mm by itself. ST documents this in
`UM2039 <https://www.st.com/resource/en/user_manual/dm00279088.pdf>`_, section 6.8. One of
their employees `explains <https://community.st.com/imaging-sensors-49/gpio-use-of-vl53l0x-66666>`__
that the threshold was "programmed as a byte not an integer", and that anything above that
`needs a software patch <https://community.st.com/mems-sensors-48/vl53l0x-2ma-current-consumption-when-gpio1-interrupt-is-configured-66490>`__.

``start_continuous()`` loads that patch when it's needed: for ``CROSSED_HIGH``,
``CROSSED_OUT``, and for ``CROSSED_LOW`` with a threshold above 255mm. These are the same
cases as in ST's own driver. ``stop_continuous()`` turns it off again. It has some downsides:

* Starting blocks for longer, as it's another 145 register writes.
* Ranges read about 12mm shorter (measured on one sensor, at 15cm and 55cm).
* According to ST, the sensor can't use its low power mode with the patch.
* It's only for continuous mode. For single measurements, the limit is always 254mm.

To avoid the patch, use ``MEASURE_READY`` and compare the range yourself.

Asyncio
=======

``range`` blocks until the measurement is done. With asyncio, use ``read()`` instead, and
other tasks keep running in the meantime:

.. code-block:: python

    import asyncio
    import machine
    import vl53l0x

    async def main():
        i2c = machine.I2C(1, freq=400000)
        vl53 = vl53l0x.VL53L0X(i2c)
        while True:
            print("Range: {0}mm".format(await vl53.read()))

    asyncio.run(main())

``read()`` always waits for a new measurement. In continuous mode there's also
``latest()``, which immediately returns the most recent one, or ``None`` if the first one
isn't done yet.

Without asyncio, use ``read_sync()``. It's the same as ``read()``, but blocks. Everything
else, including ``latest()``, is a normal function that works with or without asyncio.

To sleep until something is in range, combine ``latest()`` with an interrupt:

.. code-block:: python

    import asyncio
    import machine
    import vl53l0x

    async def main():
        flag = asyncio.ThreadSafeFlag()
        # Whichever pin the sensor's GPIO1 is connected to
        gpio1 = machine.Pin(17, machine.Pin.IN, machine.Pin.PULL_UP)
        gpio1.irq(trigger=machine.Pin.IRQ_FALLING, handler=lambda pin: flag.set())

        i2c = machine.I2C(1, freq=400000)
        vl53 = vl53l0x.VL53L0X(i2c)
        vl53.set_thresholds(200, 400)
        vl53.set_gpio_config(vl53l0x.GpioConfig.CROSSED_LOW)
        flag.clear()  # setting up the sensor can trigger the pin
        vl53.start_continuous()

        while True:
            await flag.wait()
            print("Something at {0}mm".format(vl53.latest()))

    asyncio.run(main())

* ``read()`` needs MicroPython 1.21 or newer, for the ``asyncio`` module.
* With ``MEASURE_READY``, use either ``read()`` or ``latest()``, not both at once.
  ``latest()`` takes the "new measurement" flag that ``read()`` is waiting for.
* I2C transfers and the constructor still block. Continuous mode has the least overhead
  per reading.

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
* `examples/vl53l0x_asyncio.py <examples/vl53l0x_asyncio.py>`_: read the range while other tasks run
* `examples/vl53l0x_asyncio_interrupt.py <examples/vl53l0x_asyncio_interrupt.py>`_: sleep until something is close
