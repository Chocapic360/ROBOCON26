from smbus2 import SMBus
import time

BUS_NUM = 1
ARDUINO_ADDR = 0x08

class RobotI2C:
    CMD_SERVO = 0x01
    CMD_MOTORS = 0x02
    CMD_ULTRASONIC = 0x03
    CMD_LINE = 0x04
    CMD_LED = 0x05
    CMD_STOP = 0x06

    ULTRASONIC_SERVO_ID = 0

    def __init__(self, bus_num=BUS_NUM, addr=ARDUINO_ADDR):
        self.bus_num = bus_num
        self.addr = addr
        self.bus = SMBus(bus_num)

    def close(self):
        self.bus.close()

    def set_servo(self, servo_id, angle):
        angle = max(0, min(180, angle))
        self.bus.write_i2c_block_data(self.addr, self.CMD_SERVO, [servo_id, angle])
        time.sleep(0.05)  # give Arduino time to move servo

    def set_ultrasonic_angle(self, angle):
        self.set_servo(self.ULTRASONIC_SERVO_ID, angle)

    def center_ultrasonic(self):
        self.set_ultrasonic_angle(90)

    def look_left(self):
        self.set_ultrasonic_angle(150)

    def look_right(self):
        self.set_ultrasonic_angle(30)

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

    def read_ultrasonic_cm(self):
        self.bus.write_byte(self.addr, self.CMD_ULTRASONIC)
        time.sleep(0.05)  # give Arduino time to measure
        data = self.bus.read_i2c_block_data(self.addr, 0, 2)
        distance_cm = (data[0] << 8) | data[1] # IDK what this does yet
        return distance_cm

    def read_line_digital(self): # this is unlikely to work
        self.bus.write_byte(self.addr, self.CMD_LINE)
        time.sleep(0.01)
        data = self.bus.read_i2c_block_data(self.addr, 0, 3)
        return {
            "left": data[0],
            "center": data[1],
            "right": data[2]
        }

    def led_clear(self):
        self.bus.write_i2c_block_data(self.addr, self.CMD_LED, [0])

    def led_brightness(self, value):
        value = max(0, min(15, value))
        self.bus.write_i2c_block_data(self.addr, self.CMD_LED, [1, value])

    def led_bitmap_8x8(self, rows):
        if len(rows) != 8:
            raise ValueError("rows must contain 8 bytes")
        self.bus.write_i2c_block_data(self.addr, self.CMD_LED, [2] + rows)