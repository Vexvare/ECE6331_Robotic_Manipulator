from sendPacket import move, setInitPos, pos, ser
from time import sleep
global pos
# If needed, use pos only as read only

### POSITIONS
POS_INIT = [1550, 1450, 1110, 930]
POS_LOOK = [1550, 1450, 1700, 2000]
POS_GRAB = [1550, 2000, 2000, 1200]
POS_GRAB_2 = [1550, 2100, 1800, 1400]
POS_GRAB_3 = [1550, 2200, 1600, 1600]
###
move(POS_INIT)
sleep(2)
move(POS_LOOK)
sleep(2)
move(POS_GRAB)
sleep(2)
move(POS_GRAB_2)
sleep(2)
move(POS_GRAB_3)
sleep(2)
move(POS_INIT)
sleep(2)
move(POS_LOOK)
sleep(2)
move(POS_GRAB)
sleep(2)
move(POS_GRAB_2)
sleep(2)
move(POS_GRAB_3)
ser.close()