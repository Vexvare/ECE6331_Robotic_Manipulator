import cv2 as cv
from pyapriltags import Detector
from colors import *
from r2rpy import r2pry
import os

DEVICE = "/dev/video4"
BACKEND = cv.CAP_V4L2

# Camera intrinsics
# [[fx  gam  cx]
#  [0   fy   cy]
#  [0   0    1 ]]
# [[617.75383298   0.         416.13587915]
#  [  0.         623.4673135  309.80163592]
#  [  0.           0.           1.        ]]
c = [[617.75383298,   0,         416.13587915],
     [0,         623.4673135,  309.80163592],
     [0,           0,           1]]


def main() -> int:
    os.system("cameractrls -d /dev/video4 -c saturation=64")
    os.system("cameractrls -d /dev/video4 -c auto_exposure=manual_mode")
    os.system("cameractrls -d /dev/video4 -c exposure_time_absolute=1000")
    os.system("cameractrls -d /dev/video4 -c contrast=200")
    os.system("cameractrls -d /dev/video4 -c sharpness=0")
    cam = cv.VideoCapture(DEVICE, BACKEND)
    cam.set(cv.CAP_PROP_FRAME_HEIGHT, 600)
    cam.set(cv.CAP_PROP_FRAME_WIDTH, 800)
    if (cam.isOpened()):
        print(f"{CYAN}[ STATUS ]{ENDC} Opened video stream")
    while (cam.isOpened()):
        ret, frame = cam.read()
        key = cv.waitKey(1)
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        det = Detector(families="tag36h11")
        tags = det.detect(gray, estimate_tag_pose=True, camera_params=(
            c[0][0], c[1][1], c[0][2], c[1][2]), tag_size=0.0467)
        referenceT = None
        for tag in tags:
            (cornerA, cornerB, cornerC, cornerD) = tag.corners

            cornerA = (int(cornerA[0]), int(cornerA[1]))
            cornerB = (int(cornerB[0]), int(cornerB[1]))
            cornerC = (int(cornerC[0]), int(cornerC[1]))
            cornerD = (int(cornerD[0]), int(cornerD[1]))

            # Draw a rectangle using the corners
            cv.line(frame, cornerA, cornerB, (255, 0, 255), 2)
            cv.line(frame, cornerB, cornerC, (255, 0, 255), 2)
            cv.line(frame, cornerC, cornerD, (255, 0, 255), 2)
            cv.line(frame, cornerD, cornerA, (255, 0, 255), 2)

            R = tag.pose_R
            T = tag.pose_t
            if(tag.tag_id == 0):
                referenceT = T
            p, r, y = r2pry(R)
            cv.putText(frame,
                       f"ID: {tag.tag_id}",
                       (cornerB[0]+10, cornerB[1]+10),
                       fontFace=cv.FONT_HERSHEY_PLAIN,
                       fontScale=1.3, color=(255, 0, 255), thickness=1)
            cv.putText(frame,
                       f"RPY: ({int(r)},{int(p)},{int(y)})\nXYZ: ({
                           int((T[0][0] - referenceT[0][0])*100)},{int((T[1][0] - referenceT[1][0])*100)},{int((T[2][0] - referenceT[2][0])*100)})",
                       (cornerB[0]+10, cornerB[1]+30),
                       fontFace=cv.FONT_HERSHEY_PLAIN,
                       fontScale=1.3, color=(255, 0, 255), thickness=1)

        cv.imshow("tags", frame)
        if (key == ord('q')):
            break
    cam.release()
    cv.destroyAllWindows()
    return 0


if (__name__ == "__main__"):
    ret = main()
    exit(ret)
