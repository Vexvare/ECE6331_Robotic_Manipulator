import serial
from time import sleep
from accel import cubicAccel
import numpy as np
from matplotlib import pyplot as plt

PORT: str   = "/dev/ttyACM0"
BAUD: int   = 115200

SERIAL: bool = True
ser = None
if(SERIAL): 
    ser = serial.Serial(port=PORT, baudrate=BAUD, timeout=0.2)
    sleep(2)
else: print("No serial, print only")

# returns tuple of (loByte, hiByte)
def _uint2bytes(data: int) -> tuple:
    string = format(data, 'b')
    bits = len(string)
    output = ""
    for _ in range(0, 16 - bits):
        output = f"{output}0"
    output = f"{output}{string}"
    hiByteString = output[0:8]
    loByteString = output[8:16]
    loByte = 0
    hiByte = 0
    for i in range(0, 8):
        if hiByteString[i] == '1': hiByte += 2**(7-i)
    for i in range(0, 8):
        if loByteString[i] == '1': loByte += 2**(7-i)
    return (loByte, hiByte)

# true  -> closed
# false -> open
def _sendGripper(state: bool) -> None:
    if(not state): ser.write(0x74)
    else: ser.write(0x75)


def _sendJ(data: list, header: int, endPos) -> None:
    arr = bytearray()   # empty output byte array
    arr.append(header)    # add start byte
    posLen = 2 * len(data)  # 2 bytes per value, N values
    arr.append(posLen)
    qf0 = _uint2bytes(endPos)
    arr.append(qf0[0])
    arr.append(qf0[1])
    posBytes: list = []
    for i in data:
        posBytes.append(_uint2bytes(i))
    for i in posBytes:
        arr.append(i[0])
        arr.append(i[1])
    print(f"\nData to send: ")
    print(f"Header: ")
    for i in range(0, 4):
        print(f"{format(arr[i], '02X')} ", end="")
        if(i == 0 or i == 1 or i == 3): print("")
    fmtCounter = 0
    print(f"Data: ")
    for i in range(4, len(arr)):
        print(f"{format(arr[i], '02X')} ", end="")
        fmtCounter += 1
        if(fmtCounter % 8 == 0): print()
    print()
    if(SERIAL): 
        written = ser.write(arr)
        ser.reset_output_buffer()
    print(f"Written {written} bytes")
    sleep(0.15)


def _calcPos(qi: int, qf: int, step: float) -> list:
    SPEED: int = 5      # steps per sec
    STEPS: int = 25
    pos: list = []
    qprev: np.uint16 = 0
    for i in range(0, STEPS):
        q = cubicAccel(qi, qf, i*step, step*STEPS)
        qtemp: np.int32 = np.uint32(q)
        qftemp: np.int32 = np.uint32(qf)
        if(abs(qtemp - qftemp) > 3): 
            pos.append(q)
            qprev = q
        else:
            pos.append(qprev)
    #for i in range(0, STEPS):
    #    q = cubicAccel(qi, qf, i*step, step*STEPS)
    #    if(q != qf): pos.append(q)
    print(f"Duration: {step*STEPS}")
    return pos

pos = [1550, 1500, 1150, 1120]

vals = [
    [0, 2, 4, 8],
    [233, 1225, 2325, 1111],
    [293, 9999, 1283, 1125]
]

finalPos = [
    [650, 2200, 2000, 700],
    [1245, 1222, 1000, 920],
    [850, 900, 849, 1000],
    [1245, 1222, 1000, 920],
    [900, 700, 1250, 1800]
]

def openGripper():
    _sendGripper(False)

def closeGripper():
    _sendGripper(True)

def setInitPos(j0: np.uint16, j1: np.uint16, j2: np.uint16, j3: np.uint16):
    pos = [j0, j1, j2, j3]

# move robot to position 'qFinal' at step time of 'step'
def move(qFinal: list, position: list, step: float = 0.05) -> list:
    pos0 = _calcPos(position[0], qFinal[0], step)
    pos1 = _calcPos(position[1], qFinal[1], step)
    pos2 = _calcPos(position[2], qFinal[2], step)
    pos3 = _calcPos(position[3], qFinal[3], step)
    position = qFinal
    _sendJ(pos0, 0x70, qFinal[0])
    _sendJ(pos1, 0x71, qFinal[1])
    _sendJ(pos2, 0x72, qFinal[2])
    _sendJ(pos3, 0x73, qFinal[3])
    return position
    
if(__name__ == "__main__"): 
    for i in finalPos:
        move(i, pos)
        sleep(2)
    if(SERIAL): ser.close()