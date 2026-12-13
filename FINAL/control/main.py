import serial
from time import sleep, monotonic
import numpy as np
from accel import cubicAccel
from r2rpy import r2pry
import cv2 as cv
from pyapriltags import Detector
from ultralytics import YOLO
from ultralytics.utils.plotting import Annotator
import os
import threading
import queue

PORT: str   = "/dev/ttyACM0"
BAUD: int   = 115200

SERIAL: bool = True
ser = None
if(SERIAL): 
    ser = serial.Serial(port=PORT, baudrate=BAUD, timeout=0.2)
    sleep(2)
    ser.flushInput()
    ser.flushOutput()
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
    data = bytearray()
    if(state == False): data.append(0x74)
    else: data.append(0x75)
    written = ser.write(data)
    print(f"Sent {written}B; data: {format(data[0], "02X")}")

def openGripper() -> None:
    _sendGripper(False)

def closeGripper() -> None:
    _sendGripper(True)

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
    print(f"Sent: ")
    for i in range(0, len(arr)):
        print(f"{format(arr[i], '02X')} ", end="")
    print()
    if(SERIAL): 
        written = ser.write(arr)
        ser.reset_output_buffer()
    print(f"Written {written} bytes")
    sleep(0.15)

def _recv() -> int:
    t0 = monotonic()
    while(ser.in_waiting == 0 and monotonic() - t0 < 3):
        pass
    data = ser.read(1)
    if(data[0] == 0x60): return 0
    else: return 1

def _calcPos(qi: int, qf: int, step: float) -> list:
    SPEED: int = 5      # steps per sec
    STEPS: int = 25
    pos: list = []
    qprev: np.uint16 = 0
    for i in range(0, STEPS):
        q = cubicAccel(qi, qf, i*step, step*STEPS)
        qtemp: np.int32 = np.uint32(q)
        qftemp: np.int32 = np.uint32(qf)
        if(q >= qf and q - qf > 3):
            pos.append(q)
            qprev = q
        elif(q < qf and qf - q > 3):
            pos.append(q)
            qprev = q
        else:
            pos.append(qprev)
    return pos

pos = [1550, 1500, 1150, 1120]

def setInitPos(j0: np.uint16, j1: np.uint16, j2: np.uint16, j3: np.uint16):
    pos = [j0, j1, j2, j3]

# move robot to position 'qFinal' at step time of 'step'
# returns 0 when movement ACK'd
def move(qFinal: list, step: float = 0.05) -> int:
    global pos
    pos0 = _calcPos(pos[0], qFinal[0], step)
    pos1 = _calcPos(pos[1], qFinal[1], step)
    pos2 = _calcPos(pos[2], qFinal[2], step)
    pos3 = _calcPos(pos[3], qFinal[3], step)
    pos = qFinal
    _sendJ(pos0, 0x70, qFinal[0])
    _sendJ(pos1, 0x71, qFinal[1])
    _sendJ(pos2, 0x72, qFinal[2])
    _sendJ(pos3, 0x73, qFinal[3])
    sleep(1.5)
    return 0

### POSITIONS
POS_INIT = [1550, 1500, 1150, 1120]
POS_LOOK = [1550, 1500, 1400, 2500]
POS_GRAB_0 = [2000, 1900, 2000, 1500]   # good
POS_GRAB_1 = [2000, 2030, 1895, 1500]
POS_GRAB_2 = [2000, 2080, 1795, 1600]
POS_DROP_SPOON = [560, 2200, 1400, 1400]
POS_DROP_FORK = [2440, 2200, 1400, 1400]
###

def test() -> None:
    sleep(5)
    move(POS_GRAB_0)
    #sleep(2)
    #move(POS_GRAB_1)
    #sleep(2)
    #move(POS_GRAB_2)
    #sleep(2)

def gripperTest():
    openGripper()
    print("Shouldn't open")
    sleep(2)
    closeGripper()
    print("Closed gripper")
    sleep(4)
    openGripper()
    print("Opened gripper")    
    sleep(3)

objectLock: bool = False
clearCache: bool = False
skipFrames: int = 0
camT: None
camS: None

def grip(angle: list, obj: str = "fork") -> None:
    global objectLock
    global skipFrames
    print(f"Gripping object of type \"{obj}\"")
    grabPos = POS_GRAB_1
    grabPos[0] = angle[0]
    preFlightPos = POS_LOOK
    preFlightPos[0] = angle[0]
    postFlightPos = preFlightPos
    dropPos: list = []
    if(obj == "fork"): 
        postFlightPos[0] = POS_DROP_FORK[0]
        dropPos = POS_DROP_FORK
    else: 
        postFlightPos[0] = POS_DROP_SPOON[0]
        dropPos = POS_DROP_SPOON
    move(grabPos)
    sleep(4)
    closeGripper()
    sleep(4)
    move(preFlightPos)
    sleep(4)
    move(postFlightPos)
    sleep(4)
    move(dropPos)
    sleep(4)
    openGripper()
    sleep(5)
    objectLock = False
    #clearCache = True
    _, frameT = camT.read()
    _, frameS = camS.read()
    _, frameT = camT.read()
    _, frameS = camS.read()



TOOL_CAM: str = "/dev/video6"
SIDE_CAM: str = "/dev/video4" 

BACKEND = cv.CAP_V4L2
cSide = [[617.75383298,   0,         416.13587915],
        [0,         623.4673135,  309.80163592],
        [0,           0,           1]]

scanAngleInit = 650
scanAngle = 650 # max 2300 
scanAngleMax = 2300
scanAngleStep = 45
lookPos = POS_LOOK

def main() -> None:
    global lookPos
    global camT
    global camS
    #os.system(f"cameractrls -d {OVHD_CAM} -c fps=10")
    os.system(f"cameractrls -d {SIDE_CAM} -c saturation=64")
    os.system(f"cameractrls -d {SIDE_CAM} -c auto_exposure=manual_mode")
    os.system(f"cameractrls -d {SIDE_CAM} -c exposure_time_absolute=600")
    os.system(f"cameractrls -d {SIDE_CAM} -c contrast=100")
    camT = cv.VideoCapture(TOOL_CAM, BACKEND)
    camT.set(cv.CAP_PROP_FRAME_HEIGHT, 600)
    camT.set(cv.CAP_PROP_FRAME_WIDTH, 800)
    camT.set(cv.CAP_PROP_BUFFERSIZE, 1)
    camS = cv.VideoCapture(SIDE_CAM, BACKEND)
    camS.set(cv.CAP_PROP_FRAME_HEIGHT, 600)
    camS.set(cv.CAP_PROP_FRAME_WIDTH, 800)
    camS.set(cv.CAP_PROP_BUFFERSIZE, 1)
    size = (
        int(camT.get(cv.CAP_PROP_FRAME_WIDTH)),
        int(camT.get(cv.CAP_PROP_FRAME_HEIGHT))
    )
    centerCT = (int(size[0]/2), int(size[1]/2))
    model = YOLO("model.pt", verbose=False)
    if(camT.isOpened() and camS.isOpened()):
        print("Cameras opened")
    lookPos[0] = scanAngle
    while(camT.isOpened() and camS.isOpened()):
        global objectLock
        global clearCache
        key = cv.waitKey(1)
        _, frameT = camT.read()
        _, frameS = camS.read()
        gray = cv.cvtColor(frameS, cv.COLOR_BGR2GRAY)
        det = Detector(families="tag36h11")
        tags = det.detect(gray, estimate_tag_pose=True, camera_params=(
            cSide[0][0], cSide[1][1], cSide[0][2], cSide[1][2]), tag_size=0.0404)
        for tag in tags:
            (cornerA, cornerB, cornerC, cornerD) = tag.corners

            cornerA = (int(cornerA[0]), int(cornerA[1]))
            cornerB = (int(cornerB[0]), int(cornerB[1]))
            cornerC = (int(cornerC[0]), int(cornerC[1]))
            cornerD = (int(cornerD[0]), int(cornerD[1]))

            # Draw a rectangle using the corners
            cv.line(frameS, cornerA, cornerB, (255, 0, 255), 3)
            cv.line(frameS, cornerB, cornerC, (255, 0, 255), 3)
            cv.line(frameS, cornerC, cornerD, (255, 0, 255), 3)
            cv.line(frameS, cornerD, cornerA, (255, 0, 255), 3)

            R = tag.pose_R
            T = tag.pose_t
            if(tag.tag_id == 0):
                referenceT = T
            p, r, y = r2pry(R)
            cv.putText(frameS,
                       f"ID: {tag.tag_id}",
                       (cornerB[0]+10, cornerB[1]+10),
                       fontFace=cv.FONT_HERSHEY_PLAIN,
                       fontScale=1.3, color=(255, 0, 255), thickness=1)
            cv.putText(frameS,
                       f"RPY: ({int(r)},{int(p)},{int(y)})\nXYZ: ({
                           int((T[0][0] - referenceT[0][0])*100)},{int((T[1][0] - referenceT[1][0])*100)},{int((T[2][0] - referenceT[2][0])*100)})",
                       (cornerB[0]+10, cornerB[1]+30),
                       fontFace=cv.FONT_HERSHEY_PLAIN,
                       fontScale=1.3, color=(255, 0, 255), thickness=1)
        move(lookPos)
        trackDataT = model.track(frameT, persist=True, verbose=False)
        centers: list = []
        objName: str = ""
        for tracker in trackDataT:
            annotator = Annotator(frameT)
            boxes = tracker.boxes
            for box in boxes:
                boxXY = box.xyxy[0]
                if(boxXY[0] > 100 and boxXY[2] < 700):
                    center = (int((boxXY[0]+boxXY[2])/2), int((boxXY[1]+boxXY[3])/2))
                    centers.append(center)
                    cv.circle(frameT, center, 3, (255, 0, 255), -1)
                    boxClass = box.cls
                    print(f"Detected \n{model.names[int(boxClass)]}\n")
                    objName = model.names[int(boxClass)]
                    annotator.box_label(boxXY, model.names[int(boxClass)])
            outFrameT = annotator.result()
        outFrameT = cv.line(outFrameT, (centerCT[0]-10, centerCT[1]), (centerCT[0]+10, centerCT[1]), (255, 0, 255), 1)
        outFrameT = cv.line(outFrameT, (centerCT[0], centerCT[1]-10), (centerCT[0], centerCT[1]+10), (255, 0, 255), 1)
        distances: list = []
        if(len(centers) > 0):
            for i in range(0, len(centers)):
                dist = (int((centerCT[0] - centers[i][0])**2) + int((centerCT[1] - centers[i][1])**2))**(0.5)
                distances.append(dist)
            shortest = min(distances)
            closestIdx = -1
            for i in range(0, len(distances)):
                if(distances[i] == shortest): closestIdx = i
                break
            outFrameT = cv.line(outFrameT, (centerCT[0], centerCT[1]), (centers[closestIdx][0],centers[closestIdx][1]), (120, 0, 255), 1)

        if(len(centers) > 0):
            closestX = centers[closestIdx][0]
            distX = abs(centerCT[0] - closestX)
            if(closestX > centerCT[0]):
                print(f"ClosestCT > center by: {distX}")
                if(distX >= 80):
                    lookPos[0] -= 25
                    objectLock = True
                elif(distX < 80 and distX >= 50):
                    lookPos[0] -= 10
                    objectLock = True
                elif(distX < 50 and distX >= 25):
                    lookPos[0] -= 5
                    objectLock = True
                elif(distX < 25 and distX >= 6):
                    lookPos[0] -= 2
                    objectLock = True
                else:
                    lookPos[0] += 2
                    move(lookPos)
                    grip(lookPos, objName)
            elif(closestX < centerCT[0]):
                print(f"ClosestCT < center by: {distX}")
                if(distX >= 80):
                    lookPos[0] += 25
                    objectLock = True
                elif(distX < 80 and distX >= 50):
                    lookPos[0] += 10
                    objectLock = True
                elif(distX < 50 and distX >= 25):
                    lookPos[0] += 5
                    objectLock = True
                elif(distX < 25 and distX >= 6):
                    lookPos[0] += 2
                    objectLock = True
                else:
                    lookPos[0] -= 2
                    move(lookPos)
                    grip(lookPos, objName)
            else:   # quick gripping sequence on this offchance the x-coordinate aligns perfectly
                grip(lookPos, objName)
        if(not objectLock):
            if(lookPos[0] < scanAngleMax):
                lookPos[0] += scanAngleStep
            else:
                lookPos[0] = scanAngleInit
        cv.imshow("tags", outFrameT)
        cv.imshow("side", frameS)
        if (key == ord('q')):
            break
    camS.release()
    camT.release()
    cv.destroyAllWindows()

if(__name__ == "__main__"):

    main()
    ser.close()
    exit(0)