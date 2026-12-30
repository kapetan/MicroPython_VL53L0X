# The MIT License (MIT)
#
# Copyright (c) 2017 Tony DiCola for Adafruit Industries
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
"""
`micropython-vl53l0x`
====================================================

MicroPython driver for the VL53L0X distance sensor.  This code is adapted
from the pololu driver here:
https://github.com/pololu/vl53l0x-arduino

See usage in the examples/vl53l0x_simpletest.py file.

* Original author(s): Tony DiCola

Implementation Notes
--------------------

**Hardware:**

* Adafruit `VL53L0X Time of Flight Distance Sensor - ~30 to 1000mm
  <https://www.adafruit.com/product/3317>`_ (Product ID: 3317)

**Software:**

* MicroPython 1.12
"""
import time
from micropython import const

# Configuration constants:
_SYSRANGE_START = const(0x00)
_SYSTEM_THRESH_HIGH = const(0x0C)
_SYSTEM_THRESH_LOW = const(0x0E)
_SYSTEM_SEQUENCE_CONFIG = const(0x01)
_SYSTEM_RANGE_CONFIG = const(0x09)
_SYSTEM_INTERMEASUREMENT_PERIOD = const(0x04)
_SYSTEM_INTERRUPT_CONFIG_GPIO = const(0x0A)
_GPIO_HV_MUX_ACTIVE_HIGH = const(0x84)
_SYSTEM_INTERRUPT_CLEAR = const(0x0B)
_RESULT_INTERRUPT_STATUS = const(0x13)
_RESULT_RANGE_STATUS = const(0x14)
_RESULT_CORE_AMBIENT_WINDOW_EVENTS_RTN = const(0xBC)
_RESULT_CORE_RANGING_TOTAL_EVENTS_RTN = const(0xC0)
_RESULT_CORE_AMBIENT_WINDOW_EVENTS_REF = const(0xD0)
_RESULT_CORE_RANGING_TOTAL_EVENTS_REF = const(0xD4)
_RESULT_PEAK_SIGNAL_RATE_REF = const(0xB6)
_ALGO_PART_TO_PART_RANGE_OFFSET_MM = const(0x28)
_I2C_SLAVE_DEVICE_ADDRESS = const(0x8A)
_MSRC_CONFIG_CONTROL = const(0x60)
_PRE_RANGE_CONFIG_MIN_SNR = const(0x27)
_PRE_RANGE_CONFIG_VALID_PHASE_LOW = const(0x56)
_PRE_RANGE_CONFIG_VALID_PHASE_HIGH = const(0x57)
_PRE_RANGE_MIN_COUNT_RATE_RTN_LIMIT = const(0x64)
_FINAL_RANGE_CONFIG_MIN_SNR = const(0x67)
_FINAL_RANGE_CONFIG_VALID_PHASE_LOW = const(0x47)
_FINAL_RANGE_CONFIG_VALID_PHASE_HIGH = const(0x48)
_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = const(0x44)
_PRE_RANGE_CONFIG_SIGMA_THRESH_HI = const(0x61)
_PRE_RANGE_CONFIG_SIGMA_THRESH_LO = const(0x62)
_PRE_RANGE_CONFIG_VCSEL_PERIOD = const(0x50)
_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI = const(0x51)
_PRE_RANGE_CONFIG_TIMEOUT_MACROP_LO = const(0x52)
_SYSTEM_HISTOGRAM_BIN = const(0x81)
_HISTOGRAM_CONFIG_INITIAL_PHASE_SELECT = const(0x33)
_HISTOGRAM_CONFIG_READOUT_CTRL = const(0x55)
_FINAL_RANGE_CONFIG_VCSEL_PERIOD = const(0x70)
_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI = const(0x71)
_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_LO = const(0x72)
_CROSSTALK_COMPENSATION_PEAK_RATE_MCPS = const(0x20)
_MSRC_CONFIG_TIMEOUT_MACROP = const(0x46)
_SOFT_RESET_GO2_SOFT_RESET_N = const(0xBF)
_IDENTIFICATION_MODEL_ID = const(0xC0)
_IDENTIFICATION_REVISION_ID = const(0xC2)
_OSC_CALIBRATE_VAL = const(0xF8)
_GLOBAL_CONFIG_VCSEL_WIDTH = const(0x32)
_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 = const(0xB0)
_GLOBAL_CONFIG_SPAD_ENABLES_REF_1 = const(0xB1)
_GLOBAL_CONFIG_SPAD_ENABLES_REF_2 = const(0xB2)
_GLOBAL_CONFIG_SPAD_ENABLES_REF_3 = const(0xB3)
_GLOBAL_CONFIG_SPAD_ENABLES_REF_4 = const(0xB4)
_GLOBAL_CONFIG_SPAD_ENABLES_REF_5 = const(0xB5)
_GLOBAL_CONFIG_REF_EN_START_SELECT = const(0xB6)
_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD = const(0x4E)
_DYNAMIC_SPAD_REF_EN_START_OFFSET = const(0x4F)
_POWER_MANAGEMENT_GO1_POWER_FORCE = const(0x80)
_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV = const(0x89)
_ALGO_PHASECAL_LIM = const(0x30)
_ALGO_PHASECAL_CONFIG_TIMEOUT = const(0x30)
_VCSEL_PERIOD_PRE_RANGE = const(0)
_VCSEL_PERIOD_FINAL_RANGE = const(1)


class GpioConfig:  # pylint: disable=too-few-public-methods
    """What the GPIO1 pin signals, for `VL53L0X.set_gpio_config`"""

    OFF = const(0)
    CROSSED_LOW = const(1)  # range < low threshold
    CROSSED_HIGH = const(2)  # range > high threshold
    CROSSED_OUT = const(3)  # range < low threshold, or > high threshold
    MEASURE_READY = const(4)  # every new measurement


# ST's patch for threshold interrupts above 254mm.
#
# Why: the sensor can't reliably compare ranges above 254mm by itself.
# - ST's UM2039, section 6.8, documents the limit, and that their driver loads "specific
#   tuning parameters" to get past it, in continuous mode only:
#   https://www.st.com/resource/en/user_manual/dm00279088.pdf
# - An ST employee says that the threshold "was programmed as a byte not an integer":
#   https://community.st.com/imaging-sensors-49/gpio-use-of-vl53l0x-66666
#   and that above 255mm "a software patch is required", which rules out low power mode:
#   https://community.st.com/mems-sensors-48/vl53l0x-2ma-current-consumption-when-gpio1-interrupt-is-configured-66490
# - What we measured fits with the sensor comparing the high and low bytes of the range in
#   mm separately, and only signalling if both are past the threshold. For example, at
#   562mm (2 * 256 + 50) it missed a low threshold of 800mm (3 * 256 + 32).
#
# What: ST doesn't document the contents. It writes 124 consecutive bytes to a hidden
# register page (0x0E), some more settings to page 0x04, and then sets register 0x70 there,
# which seems to enable it. Clearing that is how ST's driver turns it off.
#
# When: see _needs_threshold_patch().
#
# From vl53l0x_interrupt_threshold_settings.h in ST's VL53L0X api 1.0.4 (STSW-IMG005):
#
# Register, value, register, value...
_THRESHOLD_PATCH = (
    b"\xff\x00\x80\x01\xff\x01\x00\x00\xff\x01\x4f\x02\xff\x0e\x00\x03"
    b"\x01\x84\x02\x0a\x03\x03\x04\x08\x05\xc8\x06\x03\x07\x8d\x08\x08"
    b"\x09\xc6\x0a\x01\x0b\x02\x0c\x00\x0d\xd5\x0e\x18\x0f\x12\x10\x01"
    b"\x11\x82\x12\x00\x13\xd5\x14\x18\x15\x13\x16\x03\x17\x86\x18\x0a"
    b"\x19\x09\x1a\x08\x1b\xc2\x1c\x03\x1d\x8f\x1e\x0a\x1f\x06\x20\x01"
    b"\x21\x02\x22\x00\x23\xd5\x24\x18\x25\x22\x26\x01\x27\x82\x28\x00"
    b"\x29\xd5\x2a\x18\x2b\x0b\x2c\x28\x2d\x78\x2e\x28\x2f\x91\x30\x00"
    b"\x31\x0b\x32\x00\x33\x0b\x34\x00\x35\xa1\x36\x00\x37\xa0\x38\x00"
    b"\x39\x04\x3a\x28\x3b\x30\x3c\x0c\x3d\x04\x3e\x0f\x3f\x79\x40\x28"
    b"\x41\x1e\x42\x2f\x43\x87\x44\x00\x45\x0b\x46\x00\x47\x0b\x48\x00"
    b"\x49\xa7\x4a\x00\x4b\xa6\x4c\x00\x4d\x04\x4e\x01\x4f\x00\x50\x00"
    b"\x51\x80\x52\x09\x53\x08\x54\x01\x55\x00\x56\x0f\x57\x79\x58\x09"
    b"\x59\x05\x5a\x00\x5b\x60\x5c\x05\x5d\xd1\x5e\x0c\x5f\x3c\x60\x00"
    b"\x61\xd0\x62\x0b\x63\x03\x64\x28\x65\x10\x66\x2a\x67\x39\x68\x0b"
    b"\x69\x02\x6a\x28\x6b\x10\x6c\x2a\x6d\x61\x6e\x0c\x6f\x00\x70\x0f"
    b"\x71\x79\x72\x00\x73\x0b\x74\x00\x75\x0b\x76\x00\x77\xa1\x78\x00"
    b"\x79\xa0\x7a\x00\x7b\x04\xff\x04\x79\x1d\x7b\x27\x96\x0e\x97\xfe"
    b"\x98\x03\x99\xef\x9a\x02\x9b\x44\x73\x07\x70\x01\xff\x01\x00\x01"
    b"\xff\x00"
)


def _decode_timeout(val):
    # format: "(LSByte * 2^MSByte) + 1"
    return float(val & 0xFF) * (2**((val & 0xFF00) >> 8)) + 1


def _encode_timeout(timeout_mclks):
    # format: "(LSByte * 2^MSByte) + 1"
    timeout_mclks = int(timeout_mclks) & 0xFFFF
    ls_byte = 0
    ms_byte = 0
    if timeout_mclks > 0:
        ls_byte = timeout_mclks - 1
        while ls_byte > 255:
            ls_byte >>= 1
            ms_byte += 1
        return ((ms_byte << 8) | (ls_byte & 0xFF)) & 0xFFFF
    return 0


def _timeout_mclks_to_microseconds(timeout_period_mclks, vcsel_period_pclks):
    macro_period_ns = ((2304 * (vcsel_period_pclks) * 1655) + 500) // 1000
    return ((timeout_period_mclks * macro_period_ns) + (macro_period_ns // 2)) // 1000


def _timeout_microseconds_to_mclks(timeout_period_us, vcsel_period_pclks):
    macro_period_ns = ((2304 * (vcsel_period_pclks) * 1655) + 500) // 1000
    return ((timeout_period_us * 1000) + (macro_period_ns // 2)) // macro_period_ns


class VL53L0X:  # pylint: disable=too-many-instance-attributes
    """Driver for the VL53L0X distance sensor."""

    # Class-level buffer for reading and writing data with the sensor.
    # This reduces memory allocations but means the code is not re-entrant or
    # thread safe!
    _BUFFER_8 = bytearray(1)
    _BUFFER_16 = bytearray(2)
    _BUFFER_24 = bytearray(3)
    _BUFFER_40 = bytearray(5)

    def __init__(self, i2c, address=41, io_timeout_ms=0):
        self._i2c = i2c
        self._address = address
        self.io_timeout_ms = io_timeout_ms
        self._continuous_mode = False
        self._shot_started = False
        self._gpio_mode = GpioConfig.MEASURE_READY
        self._threshold_patch = False
        self._cycle_ms = 0
        self._first_result_at = 0
        self._first_result_done = False
        # Check identification registers for expected values.
        # From section 3.2 of the datasheet.
        if (
            self._read_u8(0xC0) != 0xEE
            or self._read_u8(0xC1) != 0xAA
            or self._read_u8(0xC2) != 0x10
        ):
            raise RuntimeError(
                "Failed to find expected ID register values. Check wiring!"
            )
        # Initialize access to the sensor.  This is based on the logic from:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        # Set I2C standard mode.
        for pair in ((0x88, 0x00), (0x80, 0x01), (0xFF, 0x01), (0x00, 0x00)):
            self._write_u8(pair[0], pair[1])
        self._stop_variable = self._read_u8(0x91)
        for pair in ((0x00, 0x01), (0xFF, 0x00), (0x80, 0x00)):
            self._write_u8(pair[0], pair[1])
        # disable SIGNAL_RATE_MSRC (bit 1) and SIGNAL_RATE_PRE_RANGE (bit 4)
        # limit checks
        config_control = self._read_u8(_MSRC_CONFIG_CONTROL) | 0x12
        self._write_u8(_MSRC_CONFIG_CONTROL, config_control)
        # set final range signal rate limit to 0.25 MCPS (million counts per
        # second)
        self.signal_rate_limit = 0.25
        self._write_u8(_SYSTEM_SEQUENCE_CONFIG, 0xFF)
        spad_count, spad_is_aperture = self._get_spad_info()
        # The SPAD map (RefGoodSpadMap) is read by
        # VL53L0X_get_info_from_device() in the API, but the same data seems to
        # be more easily readable from GLOBAL_CONFIG_SPAD_ENABLES_REF_0 through
        # _6, so read it from there.
        ref_spad_map = bytearray(6)

        self._BUFFER_8[0] = _GLOBAL_CONFIG_SPAD_ENABLES_REF_0
        self._i2c.writeto(self._address, self._BUFFER_8)
        self._i2c.readfrom_into(self._address, ref_spad_map)

        ref_spad_map = self._BUFFER_8 + ref_spad_map

        for pair in (
            (0xFF, 0x01),
            (_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00),
            (_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C),
            (0xFF, 0x00),
            (_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4),
        ):
            self._write_u8(pair[0], pair[1])

        first_spad_to_enable = 12 if spad_is_aperture else 0
        spads_enabled = 0
        for i in range(48):
            if i < first_spad_to_enable or spads_enabled == spad_count:
                # This bit is lower than the first one that should be enabled,
                # or (reference_spad_count) bits have already been enabled, so
                # zero this bit.
                ref_spad_map[1 + (i // 8)] &= ~(1 << (i % 8))
            elif (ref_spad_map[1 + (i // 8)] >> (i % 8)) & 0x1 > 0:
                spads_enabled += 1

        self._i2c.writeto(self._address, ref_spad_map)

        for pair in (
            (0xFF, 0x01),
            (0x00, 0x00),
            (0xFF, 0x00),
            (0x09, 0x00),
            (0x10, 0x00),
            (0x11, 0x00),
            (0x24, 0x01),
            (0x25, 0xFF),
            (0x75, 0x00),
            (0xFF, 0x01),
            (0x4E, 0x2C),
            (0x48, 0x00),
            (0x30, 0x20),
            (0xFF, 0x00),
            (0x30, 0x09),
            (0x54, 0x00),
            (0x31, 0x04),
            (0x32, 0x03),
            (0x40, 0x83),
            (0x46, 0x25),
            (0x60, 0x00),
            (0x27, 0x00),
            (0x50, 0x06),
            (0x51, 0x00),
            (0x52, 0x96),
            (0x56, 0x08),
            (0x57, 0x30),
            (0x61, 0x00),
            (0x62, 0x00),
            (0x64, 0x00),
            (0x65, 0x00),
            (0x66, 0xA0),
            (0xFF, 0x01),
            (0x22, 0x32),
            (0x47, 0x14),
            (0x49, 0xFF),
            (0x4A, 0x00),
            (0xFF, 0x00),
            (0x7A, 0x0A),
            (0x7B, 0x00),
            (0x78, 0x21),
            (0xFF, 0x01),
            (0x23, 0x34),
            (0x42, 0x00),
            (0x44, 0xFF),
            (0x45, 0x26),
            (0x46, 0x05),
            (0x40, 0x40),
            (0x0E, 0x06),
            (0x20, 0x1A),
            (0x43, 0x40),
            (0xFF, 0x00),
            (0x34, 0x03),
            (0x35, 0x44),
            (0xFF, 0x01),
            (0x31, 0x04),
            (0x4B, 0x09),
            (0x4C, 0x05),
            (0x4D, 0x04),
            (0xFF, 0x00),
            (0x44, 0x00),
            (0x45, 0x20),
            (0x47, 0x08),
            (0x48, 0x28),
            (0x67, 0x00),
            (0x70, 0x04),
            (0x71, 0x01),
            (0x72, 0xFE),
            (0x76, 0x00),
            (0x77, 0x00),
            (0xFF, 0x01),
            (0x0D, 0x01),
            (0xFF, 0x00),
            (0x80, 0x01),
            (0x01, 0xF8),
            (0xFF, 0x01),
            (0x8E, 0x01),
            (0x00, 0x01),
            (0xFF, 0x00),
            (0x80, 0x00),
        ):
            self._write_u8(pair[0], pair[1])

        self.set_gpio_config(
            GpioConfig.MEASURE_READY, polarity_high=False
        )  # active low
        self._measurement_timing_budget_us = self.measurement_timing_budget
        self._write_u8(_SYSTEM_SEQUENCE_CONFIG, 0xE8)
        self.measurement_timing_budget = self._measurement_timing_budget_us
        self._write_u8(_SYSTEM_SEQUENCE_CONFIG, 0x01)
        self._perform_single_ref_calibration(0x40)
        self._write_u8(_SYSTEM_SEQUENCE_CONFIG, 0x02)
        self._perform_single_ref_calibration(0x00)
        # "restore the previous Sequence Config"
        self._write_u8(_SYSTEM_SEQUENCE_CONFIG, 0xE8)

    def _read_u8(self, address):
        # Read an 8-bit unsigned value from the specified 8-bit address.
        self._BUFFER_8[0] = address & 0xFF
        self._i2c.writeto(self._address, self._BUFFER_8)
        self._i2c.readfrom_into(self._address, self._BUFFER_8)
        return self._BUFFER_8[0]

    def _read_u16(self, address):
        # Read a 16-bit BE unsigned value from the specified 8-bit address.
        self._BUFFER_8[0] = address & 0xFF
        self._i2c.writeto(self._address, self._BUFFER_8)
        self._i2c.readfrom_into(self._address, self._BUFFER_16)
        return (self._BUFFER_16[0] << 8) | self._BUFFER_16[1]

    def _write_u8(self, address, val):
        # Write an 8-bit unsigned value to the specified 8-bit address.
        self._BUFFER_16[0] = address & 0xFF
        self._BUFFER_16[1] = val & 0xFF
        self._i2c.writeto(self._address, self._BUFFER_16)

    def _write_u16(self, address, val):
        # Write a 16-bit BE unsigned value to the specified 8-bit address.
        self._BUFFER_24[0] = address & 0xFF
        self._BUFFER_24[1] = (val >> 8) & 0xFF
        self._BUFFER_24[2] = val & 0xFF
        self._i2c.writeto(self._address, self._BUFFER_24)

    def _write_u32(self, address, val):
        # Write a 32-bit BE unsigned value to the specified 8-bit address.
        self._BUFFER_40[0] = address & 0xFF
        self._BUFFER_40[1] = (val >> 24) & 0xFF
        self._BUFFER_40[2] = (val >> 16) & 0xFF
        self._BUFFER_40[3] = (val >> 8) & 0xFF
        self._BUFFER_40[4] = val & 0xFF
        self._i2c.writeto(self._address, self._BUFFER_40)

    def _get_spad_info(self):
        # Get reference SPAD count and type, returned as a 2-tuple of
        # count and boolean is_aperture.  Based on code from:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        for pair in ((0x80, 0x01), (0xFF, 0x01), (0x00, 0x00), (0xFF, 0x06)):
            self._write_u8(pair[0], pair[1])
        self._write_u8(0x83, self._read_u8(0x83) | 0x04)
        for pair in (
            (0xFF, 0x07),
            (0x81, 0x01),
            (0x80, 0x01),
            (0x94, 0x6B),
            (0x83, 0x00),
        ):
            self._write_u8(pair[0], pair[1])
        start = time.ticks_ms()
        while self._read_u8(0x83) == 0x00:
            if (
                self.io_timeout_ms > 0
                and time.ticks_diff(time.ticks_ms(), start) >= self.io_timeout_ms
            ):
                raise RuntimeError("Timeout waiting for VL53L0X!")
        self._write_u8(0x83, 0x01)
        tmp = self._read_u8(0x92)
        count = tmp & 0x7F
        is_aperture = ((tmp >> 7) & 0x01) == 1
        for pair in ((0x81, 0x00), (0xFF, 0x06)):
            self._write_u8(pair[0], pair[1])
        self._write_u8(0x83, self._read_u8(0x83) & ~0x04)
        for pair in ((0xFF, 0x01), (0x00, 0x01), (0xFF, 0x00), (0x80, 0x00)):
            self._write_u8(pair[0], pair[1])
        return (count, is_aperture)

    def _perform_single_ref_calibration(self, vhv_init_byte):
        # based on VL53L0X_perform_single_ref_calibration() from ST API.
        self._write_u8(_SYSRANGE_START, 0x01 | vhv_init_byte & 0xFF)
        start = time.ticks_ms()
        while (self._read_u8(_RESULT_INTERRUPT_STATUS) & 0x07) == 0:
            if (
                self.io_timeout_ms > 0
                and time.ticks_diff(time.ticks_ms(), start) >= self.io_timeout_ms
            ):
                raise RuntimeError("Timeout waiting for VL53L0X!")
        self._write_u8(_SYSTEM_INTERRUPT_CLEAR, 0x01)
        self._write_u8(_SYSRANGE_START, 0x00)

    def _get_vcsel_pulse_period(self, vcsel_period_type):
        if vcsel_period_type == _VCSEL_PERIOD_PRE_RANGE:
            val = self._read_u8(_PRE_RANGE_CONFIG_VCSEL_PERIOD)
            return (((val) + 1) & 0xFF) << 1
        elif vcsel_period_type == _VCSEL_PERIOD_FINAL_RANGE:
            val = self._read_u8(_FINAL_RANGE_CONFIG_VCSEL_PERIOD)
            return (((val) + 1) & 0xFF) << 1
        return 255

    def _get_sequence_step_enables(self):
        # based on VL53L0X_GetSequenceStepEnables() from ST API
        sequence_config = self._read_u8(_SYSTEM_SEQUENCE_CONFIG)
        tcc = (sequence_config >> 4) & 0x1 > 0
        dss = (sequence_config >> 3) & 0x1 > 0
        msrc = (sequence_config >> 2) & 0x1 > 0
        pre_range = (sequence_config >> 6) & 0x1 > 0
        final_range = (sequence_config >> 7) & 0x1 > 0
        return (tcc, dss, msrc, pre_range, final_range)

    def _get_sequence_step_timeouts(self, pre_range):
        # based on get_sequence_step_timeout() from ST API but modified by
        # pololu here:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        pre_range_vcsel_period_pclks = self._get_vcsel_pulse_period(
            _VCSEL_PERIOD_PRE_RANGE
        )
        msrc_dss_tcc_mclks = (self._read_u8(_MSRC_CONFIG_TIMEOUT_MACROP) + 1) & 0xFF
        msrc_dss_tcc_us = _timeout_mclks_to_microseconds(
            msrc_dss_tcc_mclks, pre_range_vcsel_period_pclks
        )
        pre_range_mclks = _decode_timeout(
            self._read_u16(_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI)
        )
        pre_range_us = _timeout_mclks_to_microseconds(
            pre_range_mclks, pre_range_vcsel_period_pclks
        )
        final_range_vcsel_period_pclks = self._get_vcsel_pulse_period(
            _VCSEL_PERIOD_FINAL_RANGE
        )
        final_range_mclks = _decode_timeout(
            self._read_u16(_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI)
        )
        if pre_range:
            final_range_mclks -= pre_range_mclks
        final_range_us = _timeout_mclks_to_microseconds(
            final_range_mclks, final_range_vcsel_period_pclks
        )
        return (
            msrc_dss_tcc_us,
            pre_range_us,
            final_range_us,
            final_range_vcsel_period_pclks,
            pre_range_mclks,
        )

    @property
    def signal_rate_limit(self):
        """The signal rate limit in mega counts per second."""
        val = self._read_u16(_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT)
        # Return value converted from 16-bit 9.7 fixed point to float.
        return val / (1 << 7)

    @signal_rate_limit.setter
    def signal_rate_limit(self, val):
        assert 0.0 <= val <= 511.99
        # Convert to 16-bit 9.7 fixed point value from a float.
        val = int(val * (1 << 7))
        self._write_u16(_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, val)

    @property
    def measurement_timing_budget(self):
        """The measurement timing budget in microseconds."""
        budget_us = 1910 + 960  # Start overhead + end overhead.
        tcc, dss, msrc, pre_range, final_range = self._get_sequence_step_enables()
        step_timeouts = self._get_sequence_step_timeouts(pre_range)
        msrc_dss_tcc_us, pre_range_us, final_range_us, _, _ = step_timeouts
        if tcc:
            budget_us += msrc_dss_tcc_us + 590
        if dss:
            budget_us += 2 * (msrc_dss_tcc_us + 690)
        elif msrc:
            budget_us += msrc_dss_tcc_us + 660
        if pre_range:
            budget_us += pre_range_us + 660
        if final_range:
            budget_us += final_range_us + 550
        self._measurement_timing_budget_us = budget_us
        return budget_us

    @measurement_timing_budget.setter
    def measurement_timing_budget(self, budget_us):
        assert budget_us >= 20000
        used_budget_us = 1320 + 960  # Start (diff from get) + end overhead
        tcc, dss, msrc, pre_range, final_range = self._get_sequence_step_enables()
        step_timeouts = self._get_sequence_step_timeouts(pre_range)
        msrc_dss_tcc_us, pre_range_us, _ = step_timeouts[:3]
        final_range_vcsel_period_pclks, pre_range_mclks = step_timeouts[3:]
        if tcc:
            used_budget_us += msrc_dss_tcc_us + 590
        if dss:
            used_budget_us += 2 * (msrc_dss_tcc_us + 690)
        elif msrc:
            used_budget_us += msrc_dss_tcc_us + 660
        if pre_range:
            used_budget_us += pre_range_us + 660
        if final_range:
            used_budget_us += 550
            # "Note that the final range timeout is determined by the timing
            # budget and the sum of all other timeouts within the sequence.
            # If there is no room for the final range timeout, then an error
            # will be set. Otherwise the remaining time will be applied to
            # the final range."
            if used_budget_us > budget_us:
                raise ValueError("Requested timeout too big.")
            final_range_timeout_us = budget_us - used_budget_us
            final_range_timeout_mclks = _timeout_microseconds_to_mclks(
                final_range_timeout_us, final_range_vcsel_period_pclks
            )
            if pre_range:
                final_range_timeout_mclks += pre_range_mclks
            self._write_u16(
                _FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                _encode_timeout(final_range_timeout_mclks),
            )
            self._measurement_timing_budget_us = budget_us

    @property
    def range(self):
        """Performs either a single or a continuous reading
        depending on the current mode.
        """
        if self._continuous_mode:
            return self.read_range_continuous_millimeters()
        return self.read_range_single_millimeters()

    def latest(self):
        """The most recent range in millimeters, in continuous mode, without waiting.

        Returns None if there isn't one yet, or if not in continuous mode. Repeated
        calls can return the same measurement.
        """
        if not self._continuous_mode or not self._have_first_result():
            return None
        return self._read_result()

    async def read(self, poll_ms=5):
        """Wait for a new measurement, without blocking other tasks, and return the
        range in millimeters. Works in both single and continuous mode.

        Only use from one task at a time.
        """
        import asyncio  # pylint: disable=import-outside-toplevel

        if self._continuous_mode and self._gpio_mode != GpioConfig.MEASURE_READY:
            # No flag to wait for, but this is long enough for a new one to finish
            await asyncio.sleep_ms(self._cycle_ms)
        else:
            # If an earlier read() was cancelled, pick up its measurement
            if not self._continuous_mode and not self._shot_started:
                self._start_single()
            start = time.ticks_ms()
            while not self._data_ready():
                self._check_timeout(start)
                await asyncio.sleep_ms(poll_ms)
        return self._read_result()

    def read_sync(self):
        """Like read(), but blocks everything while it waits. For code that doesn't
        use asyncio.
        """
        if self._continuous_mode and self._gpio_mode != GpioConfig.MEASURE_READY:
            time.sleep_ms(self._cycle_ms)
        else:
            if not self._continuous_mode and not self._shot_started:
                self._start_single()
            self._wait_ready()
        return self._read_result()

    def _clear_interrupt(self):
        self._write_u8(_SYSTEM_INTERRUPT_CLEAR, 0x01)

    def _start_single(self):
        self._clear_interrupt()
        # Adapted from readRangeSingleMillimeters in pololu code at:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        for pair in (
            (0x80, 0x01),
            (0xFF, 0x01),
            (0x00, 0x00),
            (0x91, self._stop_variable),
            (0x00, 0x01),
            (0xFF, 0x00),
            (0x80, 0x00),
            (_SYSRANGE_START, 0x01),
        ):
            self._write_u8(pair[0], pair[1])
        self._shot_started = True

    def _data_ready(self):
        # The interrupt status only reports the event that the gpio is configured
        # for, so it's only a "new sample" flag with MEASURE_READY. The range status
        # works in all gpio modes, but only for single measurements: in continuous
        # mode it just blips between back-to-back measurements.
        # So there's no usable flag for continuous mode with threshold interrupts.
        if self._continuous_mode:
            return (self._read_u8(_RESULT_INTERRUPT_STATUS) & 0x07) != 0
        return (self._read_u8(_SYSRANGE_START) & 0x01) == 0 and (
            self._read_u8(_RESULT_RANGE_STATUS) & 0x01
        ) != 0

    def _have_first_result(self):
        # In continuous mode, the results are junk until the first measurement is done
        if not self._first_result_done:
            self._first_result_done = (
                self._read_u8(_RESULT_INTERRUPT_STATUS) & 0x07
            ) != 0 or time.ticks_diff(time.ticks_ms(), self._first_result_at) >= 0
        return self._first_result_done

    def _check_timeout(self, start):
        if (
            self.io_timeout_ms > 0
            and time.ticks_diff(time.ticks_ms(), start) >= self.io_timeout_ms
        ):
            raise RuntimeError("Timeout waiting for VL53L0X!")

    def _wait_ready(self):
        start = time.ticks_ms()
        while not self._data_ready():
            self._check_timeout(start)

    def _read_result(self):
        # assumptions: Linearity Corrective Gain is 1000 (default)
        # fractional ranging is not enabled
        range_mm = self._read_u16(_RESULT_RANGE_STATUS + 10)
        self._first_result_done = True
        self._shot_started = False
        self._clear_interrupt()
        return range_mm

    # pylint: disable=invalid-name
    def read_range_continuous_millimeters(self):
        """Returns a range reading in millimeters when continuous mode is active.

        With the gpio set to MEASURE_READY (the default), this waits for a new
        measurement. In any other gpio mode it returns the latest measurement, and
        only waits if the first one hasn't finished yet.
        """
        # Adapted from readRangeContinuousMillimeters in pololu code at:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        if self._gpio_mode == GpioConfig.MEASURE_READY:
            self._wait_ready()
        else:
            while not self._have_first_result():
                time.sleep_ms(1)
        return self._read_result()

    def read_range_single_millimeters(self):
        """Perform a single reading of the range for an object in front of
        the sensor and return the distance in millimeters.
        """
        self._start_single()
        self._wait_ready()
        return self._read_result()

    def _needs_threshold_patch(self):
        # Same conditions as VL53L0X_CheckAndLoadInterruptSettings() in vl53l0x_api.c, from
        # ST's api. High thresholds always need it, as it's the range that's too big then.
        if self._gpio_mode == GpioConfig.CROSSED_LOW:
            return self.get_thresholds()[0] > 255
        return self._gpio_mode in (GpioConfig.CROSSED_HIGH, GpioConfig.CROSSED_OUT)

    def start_continuous(self, period_ms = 0):
        """Start continuous ranging measurements. If period_ms (optional) is 0 or not
        given, continuous back-to-back mode is used (the sensor takes measurements as
        often as possible); otherwise, continuous timed mode is used, with the given
        inter-measurement period in milliseconds determining how often the sensor
        takes a measurement.
        """
        # A leftover interrupt would look like our first result
        self._clear_interrupt()
        # Adapted from startContinuous in pololu code at:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        for pair in (
            (0x80, 0x01),
            (0xFF, 0x01),
            (0x00, 0x00),
            (0x91, self._stop_variable),
            (0x00, 0x01),
            (0xFF, 0x00),
            (0x80, 0x00),
        ):
            self._write_u8(pair[0], pair[1])

        if self._needs_threshold_patch():
            for i in range(0, len(_THRESHOLD_PATCH), 2):
                self._write_u8(
                    _THRESHOLD_PATCH[i], _THRESHOLD_PATCH[i + 1]
                )
            self._threshold_patch = True

        # The budget can be a float, but ticks_add() and sleep_ms() need ints
        self._cycle_ms = int(self._measurement_timing_budget_us) // 1000 + period_ms + 5

        if period_ms != 0:
            osc_calibrate_val = self._read_u16(_OSC_CALIBRATE_VAL)

            if osc_calibrate_val != 0:
                period_ms *= osc_calibrate_val

            self._write_u32(_SYSTEM_INTERMEASUREMENT_PERIOD, period_ms)
            self._write_u8(_SYSRANGE_START, 0x04)
        else:
            self._write_u8(_SYSRANGE_START, 0x02)

        self._first_result_at = time.ticks_add(time.ticks_ms(), self._cycle_ms)
        self._first_result_done = False
        self._continuous_mode = True

    def stop_continuous(self):
        """Stop continuous measurements.
        """
        # Adapted from stopContinuous in pololu code at:
        #   https://github.com/pololu/vl53l0x-arduino/blob/master/VL53L0X.cpp
        for pair in (
            (_SYSRANGE_START, 0x01),
            (0xFF, 0x01),
            (0x00, 0x00),
            (0x91, 0x00),
            (0x00, 0x01),
            (0xFF, 0x00),
        ):
            self._write_u8(pair[0], pair[1])

        if self._threshold_patch:
            for pair in ((0xFF, 0x04), (0x70, 0x00), (0xFF, 0x00), (0x80, 0x00)):
                self._write_u8(pair[0], pair[1])
            self._threshold_patch = False

        self._continuous_mode = False
        self._shot_started = False

    def set_address(self, new_address):
        """Set a new I2C address to the instantaited object. This is only called when using
        multiple VL53L0X sensors on the same I2C bus (SDA & SCL pins). See also the
        `example <examples.html#multiple-vl53l0x-on-same-i2c-bus>`_ for proper usage.

        :param int new_address: The 7-bit `int` that is to be assigned to the VL53L0X sensor.
            The address that is assigned should NOT be already in use by another device on the
            I2C bus.

        .. important:: To properly set the address to an individual VL53L0X sensor, you must
            first ensure that all other VL53L0X sensors (using the default address of ``0x29``)
            on the same I2C bus are in their off state by pulling the "SHDN" pins LOW. When the
            "SHDN" pin is pulled HIGH again the default I2C address is ``0x29``.
        """
        self._write_u8(_I2C_SLAVE_DEVICE_ADDRESS, new_address & 0x7F)
        self._address = new_address

    def get_gpio_config(self):
        """Returns the current GPIO1 setup, as (mode, polarity_high)"""
        mode = self._read_u8(_SYSTEM_INTERRUPT_CONFIG_GPIO) & 0x07
        polarity_high = (self._read_u8(_GPIO_HV_MUX_ACTIVE_HIGH) & 0x10) != 0
        return (mode, polarity_high)

    def set_gpio_config(self, mode, polarity_high=False):
        """Choose what the GPIO1 pin signals.

        For the threshold modes, call this and `set_thresholds` before
        `start_continuous`, which patches the sensor if they need it.

        :param int mode: One of the `GpioConfig` values.
        :param bool polarity_high: True for active high, default is active low.
        """
        self._gpio_mode = mode & 0x07
        self._write_u8(_SYSTEM_INTERRUPT_CONFIG_GPIO, self._gpio_mode)
        reg = self._read_u8(_GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10
        if polarity_high:
            reg |= 0x10
        self._write_u8(_GPIO_HV_MUX_ACTIVE_HIGH, reg)
        self._clear_interrupt()

    def get_thresholds(self):
        """Returns the interrupt thresholds in millimeters, as (low, high)"""
        # The sensor works in units of 2mm
        low = self._read_u16(_SYSTEM_THRESH_LOW) & 0x0FFF
        high = self._read_u16(_SYSTEM_THRESH_HIGH) & 0x0FFF
        return (low * 2, high * 2)

    def set_thresholds(self, low, high):
        """Set the interrupt thresholds, in whole millimeters. Rounds down to 2mm.

        Call this before `start_continuous`, which patches the sensor if needed. For single
        measurements, thresholds only work up to 254mm.
        """
        self._write_u16(_SYSTEM_THRESH_LOW, (low >> 1) & 0x0FFF)
        self._write_u16(_SYSTEM_THRESH_HIGH, (high >> 1) & 0x0FFF)
