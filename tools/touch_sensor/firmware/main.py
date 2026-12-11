# MicroPython firmware for the Seeed XIAO RP2040: stream TMAG5273 readings over USB.
#
# Scans two I2C buses for TMAG5273 sensors (Adafruit #6490 breakouts on the sensor ears):
#   bus "D4D5": I2C1, SDA = D4 (GP6), SCL = D5 (GP7)
#   bus "D6D7": I2C0, SDA = D6 (GP0), SCL = D7 (GP1)
# One ear per bus, so two ears need no address change.
#
# Output, one line each, ASCII:
#   I,<index>,<bus>,<addr hex>,<version>,<range mT>   per sensor, at boot and on "i"
#   D,<ms>,<bx0>,<by0>,<bz0>,<t0>[,<bx1>,...]           at RATE_HZ; B in mT, t in deg C
#   E,<message>                                         errors
# Input: "i" + newline repeats the I lines.
#
# Register map and conversions from the TI TMAG5273 datasheet (SLYS048); not yet
# checked on a board.

import sys
import time
import select
from machine import I2C, Pin

RATE_HZ = 100

DEVICE_CONFIG_1 = 0x00
DEVICE_CONFIG_2 = 0x01
SENSOR_CONFIG_1 = 0x02
SENSOR_CONFIG_2 = 0x03
T_CONFIG = 0x07
DEVICE_ID = 0x0D
MANUFACTURER_ID_LSB = 0x0E
T_MSB_RESULT = 0x10

# CONV_AVG = 32x (5 << 2), MAG_TEMPCO = 0.12 %/degC for NdFeB (1 << 5).
CFG1 = (1 << 5) | (5 << 2)
# Low-noise mode (LP_LN = 1), continuous measurement (OPERATING_MODE = 2).
CFG2 = (1 << 4) | 2
# MAG_CH_EN = X, Y, Z.
SENS1 = 7 << 4
# Wide range on X/Y and Z: the magnet sits about 5 mm from the Hall element.
SENS2 = 0b11
RANGE_MT = {1: 80.0, 2: 266.0}  # DEVICE_ID VER -> wide range, TMAG5273x1 / x2

BUSES = (
    ("D4D5", 1, 6, 7),
    ("D6D7", 0, 0, 1),
)


def s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def find_sensors():
    found = []
    for name, bus_id, sda, scl in BUSES:
        try:
            bus = I2C(bus_id, sda=Pin(sda), scl=Pin(scl), freq=400000)
            addrs = bus.scan()
        except OSError:
            continue
        for addr in addrs:
            try:
                mid = bus.readfrom_mem(addr, MANUFACTURER_ID_LSB, 2)
                if mid != b"\x49\x54":  # "TI", LSB first
                    continue
                ver = bus.readfrom_mem(addr, DEVICE_ID, 1)[0] & 0x03
                if ver not in RANGE_MT:
                    continue
                bus.writeto_mem(addr, DEVICE_CONFIG_1, bytes([CFG1]))
                bus.writeto_mem(addr, SENSOR_CONFIG_1, bytes([SENS1]))
                bus.writeto_mem(addr, SENSOR_CONFIG_2, bytes([SENS2]))
                bus.writeto_mem(addr, T_CONFIG, bytes([1]))
                bus.writeto_mem(addr, DEVICE_CONFIG_2, bytes([CFG2]))
                found.append((name, bus, addr, ver, RANGE_MT[ver]))
            except OSError:
                pass
    return found


def print_info(sensors):
    for i, (name, _bus, addr, ver, rng) in enumerate(sensors):
        print("I,%d,%s,0x%02x,%d,%.1f" % (i, name, addr, ver, rng))
    if not sensors:
        print("E,no TMAG5273 found on D4/D5 or D6/D7")


def read(sensor):
    _name, bus, addr, _ver, rng = sensor
    r = bus.readfrom_mem(addr, T_MSB_RESULT, 8)
    t = 25.0 + (((r[0] << 8) | r[1]) - 17508) / 60.1
    k = rng / 32768.0
    return s16(r[2], r[3]) * k, s16(r[4], r[5]) * k, s16(r[6], r[7]) * k, t


def main():
    sensors = find_sensors()
    print_info(sensors)
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    period_ms = 1000 // RATE_HZ
    next_ms = time.ticks_ms()
    line = ""
    while True:
        if poll.poll(0):
            c = sys.stdin.read(1)
            if c in "\r\n":
                if line.strip() == "i":
                    if not sensors:
                        sensors = find_sensors()
                    print_info(sensors)
                line = ""
            else:
                line += c
        now = time.ticks_ms()
        if time.ticks_diff(now, next_ms) < 0:
            continue
        next_ms = time.ticks_add(next_ms, period_ms)
        if not sensors:
            continue
        parts = ["D", str(now)]
        try:
            for s in sensors:
                bx, by, bz, t = read(s)
                parts.append("%.4f,%.4f,%.4f,%.2f" % (bx, by, bz, t))
        except OSError as e:
            print("E,read failed:", e)
            continue
        print(",".join(parts))


main()
