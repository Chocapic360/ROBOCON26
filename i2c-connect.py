from smbus2 import SMBus
import time

ARDUINO_ADDR = 0x08
BUS_NUM = 1

def move_servo(servo_id: int, angle: int) -> None:
    if not 0 <= servo_id <= 255:
        raise ValueError("servo_id must be 0-255")
    if not 0 <= angle <= 180:
        raise ValueError("angle must be 0-180")

    with SMBus(BUS_NUM) as bus:
        bus.write_i2c_block_data(ARDUINO_ADDR, servo_id, [angle])

if __name__ == "__main__":
    move_servo(0, 0)
    time.sleep(1)

    move_servo(0, 90)
    time.sleep(1)

    move_servo(0, 180)
    time.sleep(1)

    move_servo(1, 45)
    time.sleep(1)

    move_servo(1, 135)
