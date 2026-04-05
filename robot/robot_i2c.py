from smbus2 import SMBus
import time

BUS_NUM = 1
ARDUINO_ADDR = 0x08

class RobotI2C:
    CMD_MOTORS = 0x02
    CMD_ULTRASONIC = 0x03
    CMD_LINE = 0x04
    CMD_LED = 0x05
    CMD_STOP = 0x06

    def __init__(self, bus_num=BUS_NUM, addr=ARDUINO_ADDR, ultrasonic_cache_s=0.05):
        self.bus_num = bus_num
        self.addr = addr
        self.bus = SMBus(bus_num)

        # Cache latest ultrasonic reading for a short time
        self.ultrasonic_cache_s = ultrasonic_cache_s
        self._ultrasonic_cache = {
            "left": 999,
            "center": 999,
            "right": 999,
        }
        self._ultrasonic_cache_time = 0.0

    def close(self):
        self.bus.close()

    # -----------------------------
    # Motors
    # -----------------------------
    def set_motors(self, left_speed, right_speed):
        def encode(speed):
            speed = max(-255, min(255, speed))
            direction = 1 if speed >= 0 else 0
            magnitude = abs(speed)
            return direction, magnitude

        ldir, lspeed = encode(left_speed)
        rdir, rspeed = encode(right_speed)

        self.bus.write_i2c_block_data(
            self.addr,
            self.CMD_MOTORS,
            [ldir, lspeed, rdir, rspeed]
        )

    def stop(self):
        self.bus.write_byte(self.addr, self.CMD_STOP)

    # -----------------------------
    # Ultrasonic (3 sensors)
    # -----------------------------
    def _read_u16_be(self, msb, lsb):
        return (msb << 8) | lsb

    def _read_ultrasonic_raw(self):
        """
        Perform one actual I2C ultrasonic read.

        Expected Arduino response (6 bytes):
        [left_hi, left_lo, center_hi, center_lo, right_hi, right_lo]
        """
        self.bus.write_byte(self.addr, self.CMD_ULTRASONIC)
        # Small delay so Arduino can prepare the response
        time.sleep(0.005)

        data = self.bus.read_i2c_block_data(self.addr, 0, 6)

        left = self._read_u16_be(data[0], data[1])
        center = self._read_u16_be(data[2], data[3])
        right = self._read_u16_be(data[4], data[5])

        return {
            "left": left,
            "center": center,
            "right": right,
        }

    def read_ultrasonic_cm(self, force=False):
        """
        Return cached distances unless cache is stale or force=True.
        """
        now = time.monotonic()

        if (
            force
            or (now - self._ultrasonic_cache_time) > self.ultrasonic_cache_s
        ):
            self._ultrasonic_cache = self._read_ultrasonic_raw()
            self._ultrasonic_cache_time = now

        return dict(self._ultrasonic_cache)

    def refresh_distances(self):
        """
        Force one fresh read and return all three distances.
        """
        return self.read_ultrasonic_cm(force=True)

    def look_left(self):
        return self.read_ultrasonic_cm()["left"]

    def look_center(self):
        return self.read_ultrasonic_cm()["center"]

    def look_right(self):
        return self.read_ultrasonic_cm()["right"]

    def scan_distances(self):
        return self.read_ultrasonic_cm()


    # -----------------------------
    # LED
    # -----------------------------
    def led_clear(self):
        self.bus.write_i2c_block_data(self.addr, self.CMD_LED, [0])

    def led_brightness(self, value):
        value = max(0, min(15, value))
        self.bus.write_i2c_block_data(self.addr, self.CMD_LED, [1, value])

    def led_bitmap_8x8(self, rows):
        if len(rows) != 8:
            raise ValueError("rows must contain 8 bytes")
        self.bus.write_i2c_block_data(self.addr, self.CMD_LED, [2] + rows)