import cv2 as cv
import numpy as np
import os
import serial
from time import sleep
from time import monotonic
from colors import *

def nop(val):
    pass

DEVICE: str = "/dev/video4"
BACKEND     = cv.CAP_V4L2
PORT:   str = "/dev/ttyACM0"
BAUD:   int = 115200
MOVHI:  int = 150
MOVMID: int = 80
MOVLO:  int = 10
INCH:   int = 3

# Starting servo positions
STARTX: int = 1700
STARTY: int = 1000

XPOS:   int = 0
YPOS:   int = 0

ser = serial.Serial(port=PORT, baudrate=BAUD, timeout=1)

def serialWrite(data: str) -> None:
    ser.write(data.encode())

def servoInit() -> None:
    global XPOS
    global YPOS
    line = f"0,{STARTX},{STARTY};"
    print(f"{CYAN}[ INFO ]{ENDC} Initializing servo")
    XPOS = STARTX
    YPOS = STARTY
    print(f"{CYAN}[ INFO ]{ENDC} Sent command [{line}]")
    print(f"{CYAN}[ INFO ]{ENDC} Servo position at ({XPOS}, {YPOS}) (us, us)")
    serialWrite(line)
    sleep(2)

def move1D(dist: int, distx: int, threshold: int = 5) -> int:
    global XPOS
    val = XPOS
    if(distx >= 0 and abs(distx) >= MOVHI                           ):  val = XPOS - MOVHI
    if(distx >= 0 and abs(distx) >= MOVMID and abs(distx) < MOVHI   ):  val = XPOS - MOVMID
    if(distx >= 0 and abs(distx) >= MOVLO  and abs(distx) < MOVMID  ):  val = XPOS - MOVLO   
    if(distx >= 0 and abs(distx) >= INCH   and abs(distx) < MOVLO   ):  val = XPOS - INCH    
    if(distx < 0  and abs(distx) >= MOVHI                           ):  val = XPOS + MOVHI
    if(distx < 0  and abs(distx) >= MOVMID and abs(distx) < MOVHI   ):  val = XPOS + MOVMID
    if(distx < 0  and abs(distx) >= MOVLO  and abs(distx) < MOVMID  ):  val = XPOS + MOVLO
    if(distx < 0  and abs(distx) >= INCH   and abs(distx) < MOVLO   ):  val = XPOS + INCH 
    XPOS = val
    line = f"1,{val};"
    print(f"{CYAN}[ 1D ]{ENDC} (d, dx): ({dist}, {distx})\tTHR: {threshold}\t{CYAN}TX: {ENDC}[{line}]")
    serialWrite(line)
    if(abs(distx) <= threshold): 
        print(f"{GREEN}[ 1D ] Centering Done{ENDC} -> status: 0")
        return 0
    else: 
        print(f"{YELLOW}[ 1D ] Still Centering{ENDC} -> status: 1")
        return 1

def move2D(dist: int, distx: int, disty: int, threshold: int = 5) -> int:
    global XPOS
    global YPOS
    valx = XPOS
    valy = YPOS
    if(distx >= 0 and abs(distx) >= MOVHI                           ):  valx = XPOS - MOVHI
    if(distx >= 0 and abs(distx) >= MOVMID and abs(distx) < MOVHI   ):  valx = XPOS - MOVMID
    if(distx >= 0 and abs(distx) >= MOVLO  and abs(distx) < MOVMID  ):  valx = XPOS - MOVLO   
    if(distx >= 0 and abs(distx) >= INCH   and abs(distx) < MOVLO   ):  valx = XPOS - INCH    
    if(distx < 0  and abs(distx) >= MOVHI                           ):  valx = XPOS + MOVHI
    if(distx < 0  and abs(distx) >= MOVMID and abs(distx) < MOVHI   ):  valx = XPOS + MOVMID
    if(distx < 0  and abs(distx) >= MOVLO  and abs(distx) < MOVMID  ):  valx = XPOS + MOVLO
    if(distx < 0  and abs(distx) >= INCH   and abs(distx) < MOVLO   ):  valx = XPOS + INCH 

    if(disty >= 0 and abs(disty) >= MOVHI                           ):  valy = YPOS + MOVHI
    if(disty >= 0 and abs(disty) >= MOVMID and abs(disty) < MOVHI   ):  valy = YPOS + MOVMID
    if(disty >= 0 and abs(disty) >= MOVLO  and abs(disty) < MOVMID  ):  valy = YPOS + MOVLO   
    if(disty >= 0 and abs(disty) >= INCH   and abs(disty) < MOVLO   ):  valy = YPOS + INCH    
    if(disty < 0  and abs(disty) >= MOVHI                           ):  valy = YPOS - MOVHI
    if(disty < 0  and abs(disty) >= MOVMID and abs(disty) < MOVHI   ):  valy = YPOS - MOVMID
    if(disty < 0  and abs(disty) >= MOVLO  and abs(disty) < MOVMID  ):  valy = YPOS - MOVLO
    if(disty < 0  and abs(disty) >= INCH   and abs(disty) < MOVLO   ):  valy = YPOS - INCH 
    XPOS = valx
    YPOS = valy
    line = f"2,{valx},{valy};"
    print(f"{CYAN}[ 2D ]{ENDC} (d, dx, dy): ({dist}, {distx}, {disty})\tTHR: {threshold}\t{CYAN}TX: {ENDC}[{line}]")
    serialWrite(line)
    if(dist <= threshold): 
        print(f"{GREEN}[ 2D ] Centering Done{ENDC} -> status: 0")
        return 0
    else: 
        print(f"{YELLOW}[ 2D ] Still Centering{ENDC} -> status: 2")
        return 2


def main() -> int:
    #######################################
    # replace after export
    lower = np.array([140, 0, 72])
    upper = np.array([197, 185, 255])
    #######################################
    shown: bool = False
    os.system("cameractrls -d /dev/video4 -c saturation=64")
    os.system("cameractrls -d /dev/video4 -c auto_exposure=manual_mode")
    os.system("cameractrls -d /dev/video4 -c exposure_time_absolute=400")
    os.system("cameractrls -d /dev/video4 -c contrast=120")
    os.system("cameractrls -d /dev/video4 -c sharpness=0")
    os.system("cameractrls -d /dev/video4 -c power_line_frequency=60_hz")
    os.system("cameractrls -d /dev/video4 -c white_balance_automatic=0")
    os.system("cameractrls -d /dev/video4 -c white_balance_temperature=3100")
    cam = cv.VideoCapture(DEVICE, BACKEND)
    cam.set(cv.CAP_PROP_FRAME_HEIGHT, 600)
    cam.set(cv.CAP_PROP_FRAME_WIDTH, 800)
    cam.set(cv.CAP_PROP_FPS, 20.0)
    cv.namedWindow("red")
    cv.createTrackbar("H0", "red", 0, 255, nop)
    cv.createTrackbar("S0", "red", 0, 255, nop)
    cv.createTrackbar("V0", "red", 0, 255, nop)
    cv.createTrackbar("H1", "red", 0, 255, nop)
    cv.createTrackbar("S1", "red", 0, 255, nop)
    cv.createTrackbar("V1", "red", 0, 255, nop)
    cv.createTrackbar("BlurK", "red", 0, 61, nop)
    cv.createTrackbar("BlurSigmaX", "red", 0, 10, nop)
    cv.setTrackbarPos("H0", "red", lower[0])
    cv.setTrackbarPos("S0", "red", lower[1])
    cv.setTrackbarPos("V0", "red", lower[2])
    cv.setTrackbarPos("H1", "red", upper[0])
    cv.setTrackbarPos("S1", "red", upper[1])
    cv.setTrackbarPos("V1", "red", upper[2])
    ##########################################
    # replace after export
    cv.setTrackbarPos("BlurK", "red", 9)
    cv.setTrackbarPos("BlurSigmaX", "red", 8)
    ##########################################
    os.system("clear")
    servoInit()
    if(ser == None):
        print(f"{RED}[ ERROR ] SERIAL PORT NOT OPENED{ENDC}")
    else:
        print(f"{GREEN}[ STATUS ]{ENDC} Serial port {PORT} opened at baud {BAUD}")
    moveStatus: int = 0  # 0 - not started/done; 1 - incomplete 1D; 2 - incomplete 2D
    timeStart: float = monotonic()
    print()
    print(f"{YELLOW}[ INFO ]{ENDC} Commands:")
    print(f"{YELLOW}e    -> {ENDC}export HSV filter and blur params")
    print(f"{YELLOW}q    -> {ENDC}quit")
    print(f"{YELLOW}i    -> {ENDC}initialize servo, return to starting position")
    print(f"{YELLOW}s    -> {ENDC}stop center finding, OpenCV got confused")
    print(f"{YELLOW}1    -> {ENDC}start 1D center finding (X)")
    print(f"{YELLOW}2    -> {ENDC}start 2D center finding (X,Y)")
    print()
    print(f"{YELLOW}[ INFO ] {ENDC}Serial command format:")
    print(f"{YELLOW}INIT -> {ENDC}{GREEN}0{ENDC},{CYAN}<XPOS>{ENDC},{CYAN}<YPOS>{ENDC};")
    print(f"{YELLOW}1D   -> {ENDC}{GREEN}1{ENDC},{CYAN}<XPOS>{ENDC};")
    print(f"{YELLOW}2D   -> {ENDC}{GREEN}2{ENDC},{CYAN}<XPOS>{ENDC},{CYAN}<YPOS>{ENDC};\n")
    print(f"{CYAN}[ STATUS ]{ENDC} Opening video capture device {CYAN}{DEVICE}{ENDC}")
    if(cam.isOpened()):
        print(f"{CYAN}[ STATUS ]{ENDC} Opened video stream")
    while(cam.isOpened()):
        key = cv.waitKey(1)
        h0 = cv.getTrackbarPos("H0", "red")
        s0 = cv.getTrackbarPos("S0", "red")
        v0 = cv.getTrackbarPos("V0", "red")
        h1 = cv.getTrackbarPos("H1", "red")
        s1 = cv.getTrackbarPos("S1", "red")
        v1 = cv.getTrackbarPos("V1", "red")
        k = cv.getTrackbarPos("BlurK", "red")
        bsx = cv.getTrackbarPos("BlurSigmaX", "red")
        if(h0 != lower[0] or s0 != lower[1] or v0 != lower[2]):
            lower[0] = h0
            lower[1] = s0
            lower[2] = v0
        if(h1 != upper[0] or s1 != upper[1] or v1 != upper[2]):
            upper[0] = h1
            upper[1] = s1
            upper[2] = v1
        if(k % 2 != 0):
            blurK = k
        ret, frame = cam.read()
        size = (
            int(cam.get(cv.CAP_PROP_FRAME_WIDTH)),
            int(cam.get(cv.CAP_PROP_FRAME_HEIGHT))
        )
        center = (int(size[0]/2), int(size[1]/2))
        blurred = cv.GaussianBlur(frame, (blurK,blurK), bsx)
        hsv = cv.cvtColor(blurred, cv.COLOR_BGR2HSV)
        mask = cv.inRange(hsv, lower, upper)
        red = cv.bitwise_and(frame, frame, mask=mask)
        if(not shown):
            print(f"{CYAN}[ INFO ] {ENDC}Frame WxH: {CYAN}{size[0]}x{size[1]}@{cam.get(cv.CAP_PROP_FPS)}{ENDC}")
            shown = True
        contours, _ = cv.findContours(mask, cv.RETR_TREE, cv.CHAIN_APPROX_SIMPLE)
        xCoord = []
        yCoord = []
        for c in contours:
            M = cv.moments(c)
            if M["m00"] != 0:
                xCoord.append(int(M["m10"] / M["m00"]))
                yCoord.append(int(M["m01"] / M["m00"]))
            else:
                cX, cY = 0, 0
        if(len(xCoord) != 0 and len(yCoord) != 0):
            cX = int(np.average(xCoord))
            cY = int(np.average(yCoord))
        else:
            cX = 0
            cY = 0
        kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (4,4))
        dilate = cv.morphologyEx(mask, cv.MORPH_DILATE, kernel)
        crosshairSize = 100
        dilate = cv.putText(dilate, "2) MASK", (10, 25), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(255, 0, 255), thickness=1)
        frame = cv.putText(frame, "0) FRAME", (10, 25), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(255, 0, 255), thickness=1)
        if(cX != 0 and cY != 0):
            frame = cv.line(frame, (center[0], center[1]), (cX, cY), (0, 0, 0), thickness=3)
            frame = cv.line(frame, (center[0], center[1]), (cX, cY), (255, 255, 255), thickness=2)
        dist = int((int(abs(cX - center[0]))**2 + int(abs(cY - center[1]))**2)**0.5)
        dx = int(cX - center[0])
        dy = int(center[1] - cY)
        radLo = 30
        radMid = 100
        radHi = 300
        frame = cv.putText(frame, f"dxy: {dist}\ndx: {dx}\ndy: {dy}", (650, 30), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(255, 0, 255), thickness=1)
        frame = cv.line(frame, (center[0]-crosshairSize, center[1]), (center[0]+crosshairSize, center[1]), (0, 0, 0), thickness=2)
        frame = cv.line(frame, (center[0], center[1]-crosshairSize), (center[0], center[1]+crosshairSize), (0, 0, 0), thickness=2)
        frame = cv.line(frame, (center[0]-crosshairSize, center[1]), (center[0]+crosshairSize, center[1]), (255, 255, 255), thickness=1)
        frame = cv.line(frame, (center[0], center[1]-crosshairSize), (center[0], center[1]+crosshairSize), (255, 255, 255), thickness=1)
        cv.circle(frame, (center[0], center[1]), radLo, (0, 255, 0), 1)
        cv.circle(frame, (center[0], center[1]), radMid, (0, 200, 255), 1)
        cv.circle(frame, (center[0], center[1]), radHi, (0, 0, 255), 1)
        blurred = cv.putText(blurred, "1) BLURRED", (10, 25), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(255, 0, 255), thickness=1)
        if(dist > radHi): color = (0, 0, 0)
        elif(dist <= radHi and dist > radMid): color = (0, 0, 255)
        elif(dist <= radMid and dist > radLo): color = (0, 200, 255)
        else: color = (0, 255, 0)
        cv.circle(frame, (cX, cY), 6, color, 2)
        if(cX != 0 and cY != 0):
            frame = cv.putText(frame, f"({cX}, {cY})", (cX+10, cY+20), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(0,0,0), thickness=1)
        red = cv.putText(red, "3) OUTPUT", (10, 25), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(255, 0, 255), thickness=1)
        maskOut = cv.cvtColor(dilate, cv.COLOR_GRAY2BGR)
        horz0 = np.hstack((frame, blurred))
        horz1 = np.hstack((maskOut, red))
        vert = np.vstack((horz0, horz1))
        cv.imshow("red", vert)
        if(key == ord('i')):
            servoInit()
        if(key == ord('q')):
            break
        if(key == ord('e')):
            print(f"\n{CYAN}----------- Exported Params -----------{ENDC}")
            print(f"lower = np.array([{lower[0]}, {lower[1]}, {lower[2]}])")
            print(f"upper = np.array([{upper[0]}, {upper[1]}, {upper[2]}])")
            print(f"cv.setTrackbarPos(\"BlurK\", \"red\", {k})")
            print(f"cv.setTrackbarPos(\"BlurSigmaX\", \"red\", {bsx})")
            print(f"{CYAN}---------------------------------------{ENDC}\n")
        if(key == ord('s')):
            print(f"{RED}[ STATUS ]{ENDC} Centering terminated -> status: 0")
            moveStatus = 0
        if(key == ord('1') or moveStatus == 1): 
            timeNow = monotonic()
            if(timeNow - timeStart >= 1.6):
                timeStart = timeNow
                moveStatus = move1D(dist=dist, distx=dx, threshold=3)
        if(key == ord('2') or moveStatus == 2):
            timeNow = monotonic()
            if(timeNow - timeStart >= 1.6):
                timeStart = timeNow
                moveStatus = move2D(dist=dist, distx=dx, disty=dy, threshold=5)
    ser.close()
    cam.release()
    cv.destroyAllWindows()
    print(f"{GREEN}[ STATUS ] Exiting, status code 0{ENDC}")
    return 0

if(__name__ == "__main__"):
    ret = main()
    exit(ret)