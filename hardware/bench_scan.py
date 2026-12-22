# bench_scan.py - find every motor on the bus and report its health
#
#   python bench_scan.py COM5
#
# Works with one motor on the bench or six on an assembled arm.
# Requires:  pip install feetech-servo-sdk

import sys
from scservo_sdk import PortHandler, sms_sts

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
BAUD = 1000000
ADDR_POSITION, ADDR_VOLTAGE, ADDR_TEMPERATURE = 56, 62, 63

port = PortHandler(PORT)
servo = sms_sts(port)
if not port.openPort():
    raise SystemExit(f"Could not open {PORT}. Check Device Manager for the right COM number.")
port.setBaudRate(BAUD)
print(f"Scanning {PORT} at {BAUD} baud...\n")
print("ID   model   position   volts   temp")

found = []
for motor_id in range(1, 21):
    model, comm, err = servo.ping(motor_id)
    if comm != 0:
        continue
    pos, _, _ = servo.read2ByteTxRx(motor_id, ADDR_POSITION)
    volts, _, _ = servo.read1ByteTxRx(motor_id, ADDR_VOLTAGE)
    temp, _, _ = servo.read1ByteTxRx(motor_id, ADDR_TEMPERATURE)
    print(f"{motor_id:<4} {model:<7} {pos:>8}   {volts / 10:>5.1f}V  {temp:>3} C")
    found.append(motor_id)

print()
if not found:
    print("No motors answered. Check: power supply on, 3-pin cable seated,")
    print("right COM port, and that the motor is not already set to another baud rate.")
elif len(found) != len(set(found)):
    print("Duplicate IDs on the bus - fix with bench_setid.py before assembly.")
else:
    print(f"Found {len(found)} motor(s): IDs {found}")
port.closePort()
