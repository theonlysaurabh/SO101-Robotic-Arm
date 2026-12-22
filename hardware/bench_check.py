# bench_check.py - full acceptance test of ONE motor, before it goes into the arm
#
#   python bench_check.py COM5 3
#
# Checks: it answers, voltage and temperature are sane, it holds position,
# it reaches what it is told, and it ends up centred at 2048 ready for its horn.

import sys, time
from scservo_sdk import PortHandler, sms_sts

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
MOTOR_ID = int(sys.argv[2]) if len(sys.argv) > 2 else 1
CENTRE, SWING, SPEED, ACC = 2048, 400, 600, 50
ADDR_POSITION, ADDR_VOLTAGE, ADDR_TEMPERATURE, ADDR_TORQUE = 56, 62, 63, 40

port = PortHandler(PORT)
servo = sms_sts(port)
if not port.openPort():
    raise SystemExit(f"Could not open {PORT}")
port.setBaudRate(1000000)

model, comm, err = servo.ping(MOTOR_ID)
if comm != 0:
    port.closePort()
    raise SystemExit(f"No answer from ID {MOTOR_ID}. Run bench_scan.py first.")
print(f"ID {MOTOR_ID}: model {model}")

volts, _, _ = servo.read1ByteTxRx(MOTOR_ID, ADDR_VOLTAGE)
temp, _, _ = servo.read1ByteTxRx(MOTOR_ID, ADDR_TEMPERATURE)
print(f"Supply {volts / 10:.1f} V, temperature {temp} C")

def goto(target, settle=1.2):
    servo.WritePosEx(MOTOR_ID, target, SPEED, ACC)
    time.sleep(settle)
    pos, _, _ = servo.read2ByteTxRx(MOTOR_ID, ADDR_POSITION)
    print(f"  asked {target:>5}   reached {pos:>5}   error {pos - target:>5}")
    return pos

servo.write1ByteTxRx(MOTOR_ID, ADDR_TORQUE, 1)        # torque on: it will hold
print("Sweeping (keep fingers clear of the output shaft):")
start = goto(CENTRE, 1.5)
t0 = time.time(); goto(CENTRE - SWING); goto(CENTRE + SWING); goto(CENTRE)
print(f"Sweep took {time.time() - t0:.1f} s  "
      "(a 1/147 motor is visibly quicker than a 1/345 one for the same command)")

temp_after, _, _ = servo.read1ByteTxRx(MOTOR_ID, ADDR_TEMPERATURE)
print(f"Temperature after moving: {temp_after} C")
print("\nPASS if: every error above is small, it held position when you nudged it,")
print("and it is now sitting at 2048 - fit the horn WITHOUT turning the output shaft.")
print("Leaving torque ON so it holds 2048. Power off when you are ready to fit the horn.")
port.closePort()
