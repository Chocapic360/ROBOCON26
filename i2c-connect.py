from smbus2 import SMBus

Arduino_address = 0x08
BUS = 1

message = "Hi arduino"

i2c_data = [ord(c) for c in message]

with SMBus(BUS) as bus:
    bus.write_i2c_block_data(Arduino_address, 0, i2c_data)

print("Sent:", message)
