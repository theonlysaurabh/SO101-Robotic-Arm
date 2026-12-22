# bench_setid.py - give ONE motor a new ID (1-6), then label it physically
#
#   python bench_setid.py COM5 3
#
# Connect exactly ONE motor. Setting an ID writes to the motor's EEPROM:
# it is permanent until changed again, and survives power-off.

import sys
from scservo_sdk import PortHandler, sms_sts

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
NEW_ID = int(sys.argv[2]) if len(sys.argv) > 2 else 1
ADDR_ID = 5

port = PortHandler(PORT)
servo = sms_sts(port)
if not port.openPort():
    raise SystemExit(f"Could not open {PORT}")
port.setBaudRate(1000000)

present = [i for i in range(1, 21) if servo.ping(i)[1] == 0]
if len(present) != 1:
    port.closePort()
    raise SystemExit(f"Expected exactly one motor, found {present}. Unplug the others.")

old_id = present[0]
print(f"Motor found with ID {old_id}. Changing it to {NEW_ID}.")
servo.unLockEprom(old_id)                       # EEPROM is write-protected by default
servo.write1ByteTxRx(old_id, ADDR_ID, NEW_ID)
servo.LockEprom(NEW_ID)                         # lock again, using the NEW id

model, comm, err = servo.ping(NEW_ID)
print("Verified: motor answers to ID", NEW_ID if comm == 0 else "... FAILED, try again")
print(f"Now write the label on the motor with a marker:  F{NEW_ID}  or  L{NEW_ID}")
port.closePort()
