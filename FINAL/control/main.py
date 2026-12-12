from sendPacket import move, pos, setInitPos, ser, openGripper, closeGripper
from inverseKin import posToMicros
from time import sleep
import numpy as np
# If needed, use pos only as read only

### POSITIONS
POS_INIT = [1550, 1450, 1110, 930]
POS_LOOK = [1550, 1450, 1700, 2000]
POS_GRAB = [1550, 2000, 2000, 1200]
POS_GRAB_2 = [1550, 2100, 1800, 1400]
POS_GRAB_3 = [1550, 2200, 1600, 1600]
###

position = pos

def test() -> None:
    global position
    position = move(POS_INIT, position)
    sleep(2)
    position = move(POS_LOOK, position)
    sleep(2)
    position = move(POS_GRAB, position)
    sleep(2)
    position = move(POS_GRAB_2, position)
    sleep(2)
    position = move(POS_GRAB_3, position)
    sleep(2)
    position = move(POS_INIT, position)
    sleep(2)
    position = move(POS_LOOK, position)
    sleep(2)
    position = move(POS_GRAB, position)
    sleep(2)
    position = move(POS_GRAB_2, position)
    sleep(2)
    position = move(POS_GRAB_3, position)
    ser.close()


def moveX(by: int) -> None:
    initPos = [1550, 1650, 1700, 2000]  
    target = [1550, 1650+int(0.1081*by), 
              1700+int(0.1412*by), 2000-int(0.33*by)]   # [1550, 1850, 1940, 1450]
    try:                                # [0, +200, +240, -550]
        while(True):
            global position
            position = move(initPos, position)
            print(position)
            sleep(3)
            position = move(target, position)
            print(position)
            sleep(3)
    except KeyboardInterrupt:
        ser.close()
        exit(0)

def moveInv(base: np.uint16, x, z, phi) -> None:
    global position
    position = move(POS_INIT, position)
    sleep(2)
    pos0 = posToMicros(x, z, phi)
    position = move([base, pos0[0], pos0[1], pos0[2]], position)
    sleep(2)
    ser.close()

if(__name__ == "__main__"):
    moveX(2000)
    exit(0)