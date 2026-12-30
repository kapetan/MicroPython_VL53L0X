# Asyncio demo of the VL53L0X distance sensor.
# Will print the range as fast as the sensor allows, while another task keeps running.
import asyncio
import machine
import vl53l0x


async def print_range(vl53):
    while True:
        print("Range: {0}mm".format(await vl53.read()))


async def something_else():
    count = 0
    while True:
        print("Still running: {0}".format(count))
        count += 1
        await asyncio.sleep(1)


async def main():
    # Initialize I2C bus and sensor.
    i2c = machine.I2C(1, freq = 400000)
    vl53 = vl53l0x.VL53L0X(i2c)
    # Optional, but it's less work per reading than starting each one separately.
    vl53.start_continuous()
    await asyncio.gather(print_range(vl53), something_else())


asyncio.run(main())
