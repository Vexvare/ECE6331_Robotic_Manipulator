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
    sleep(1)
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
    sleep(0.1)
# accepts list as [[j0], [j1], [j2], [j3]]
#
# sends data in this format:
# 0xFF <len> <endJ0LB> <endJ0HB> <endJ1LB> <endJ1HB>
# <endJ2LB> <endJ2HB> <endJ3LB> <endJ3HB>
# <little endian data j0...j3> 
#
# parsing:
# read 1 byte
# if 0xFF, read 1 byte -> len
# read 8 bytes        -> end positions
# read <len> bytes
def _sendMove(data: list) -> None:
    arr = bytearray()   # empty output byte array
    arr.append(0x7E)    # add start byte
    posLen = 4 * 2 * len(data[0])  # 4 joints, 2 bytes per value, N values
    arr.append(posLen)
    # get end values as bytes
    qf0 = _uint2bytes(pos[0])
    qf1 = _uint2bytes(pos[1])
    qf2 = _uint2bytes(pos[2])
    qf3 = _uint2bytes(pos[3])
    # append these bytes to arr as <lo> <hi> 
    arr.append(qf0[0])
    arr.append(qf0[1])
    arr.append(qf1[0])
    arr.append(qf1[1])
    arr.append(qf2[0])
    arr.append(qf2[1])
    arr.append(qf3[0])
    arr.append(qf3[1])
    # convert all positions to bytes and append them to arr
    posBytes: list = []
    for i in data:  # i -> 1 element of data list
        for j in i:
            posBytes.append(_uint2bytes(j))
        for j in posBytes:
            arr.append(j[0])
            arr.append(j[1])
        posBytes = []

    if(SERIAL): 
        written = ser.write(arr)
        ser.reset_output_buffer()

    print(f"Data to send: ")
    print(f"Header: ")
    for i in range(0, 10):
        print(f"{format(arr[i], '02X')} ", end="")
        if(i == 0 or i == 1 or i == 9): print("")
    fmtCounter = 0
    print(f"Data: ")
    for i in range(10, len(arr)):
        print(f"{format(arr[i], '02X')} ", end="")
        fmtCounter += 1
        if(fmtCounter % 8 == 0): print()
    print()
    print(f"Written {written} bytes")


    valuesDec: list = []
    for i in range(10, len(arr)):
        if(i % 2 == 0):
            val = (arr[i+1] << 8) | arr[i]
            valuesDec.append(val)
        fmtCounter += 1

    fmtCounter = 0
    for i in range(0, len(valuesDec)):
        print(f"{valuesDec[i]} ")
        fmtCounter += 1
        if(fmtCounter % 20 == 0): print()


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

pos = [1550, 1450, 1110, 930]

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

def setInitPos(j0: np.uint16, j1: np.uint16, j2: np.uint16, j3: np.uint16):
    pos = [j0, j1, j2, j3]

# move robot to position 'qFinal' at step time of 'step'
def move(qFinal: list, step: float = 0.05):
    pos0 = _calcPos(pos[0], qFinal[0], step)
    pos1 = _calcPos(pos[1], qFinal[1], step)
    pos2 = _calcPos(pos[2], qFinal[2], step)
    pos3 = _calcPos(pos[3], qFinal[3], step)
    pos[0] = qFinal[0]
    pos[1] = qFinal[1]
    pos[2] = qFinal[2]
    pos[3] = qFinal[3]
    _sendJ(pos0, 0x70, qFinal[0])
    _sendJ(pos1, 0x71, qFinal[1])
    _sendJ(pos2, 0x72, qFinal[2])
    _sendJ(pos3, 0x73, qFinal[3])
    
if(__name__ == "__main__"): 
    for i in finalPos:
        move(i)
        sleep(2)
    if(SERIAL): ser.close()