import cv2 as cv
import numpy as np
# Use calboard.pdf as calibration pattern: letter paper, 100% scale, 15x15mm squares
# measured 14.58x14.58mm from school printer

DEVICE: str = "/dev/video4"
BACKEND     = cv.CAP_V4L2

def calibrate(image, points2d, points3d) -> None:
    h, w = image.shape[:2]
    ret, matrix, distortion, r_vecs, t_vecs = cv.calibrateCamera(
        points3d, points2d, image.shape[::-1], None, None)
    if(ret):
        print("Intrinsics:")
        print(matrix)
        print("\nDistortion:")
        print(distortion)
        #print("\nRotation:")
        #print(r_vecs)
        #print("\nTranslation:")
        #print(t_vecs)

def main() -> int:
    grid = (16, 12)     # col x row
    # Vector for 3D points
    points3d = []
    # Vector for 2D points
    points2d = []
    #  3D points real world coordinates
    objectp3d = np.zeros((1, grid[0] * grid[1], 3), np.float32)
    objectp3d[0, :, :2] = np.mgrid[0:grid[0], 0:grid[1]].T.reshape(-1, 2)
    
    cam = cv.VideoCapture(DEVICE, BACKEND)
    cam.set(cv.CAP_PROP_FRAME_HEIGHT, 600)
    cam.set(cv.CAP_PROP_FRAME_WIDTH, 800)
    cam.set(cv.CAP_PROP_FPS, 20.0)
    criteria = (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    cornerCount = 0
    while(cam.isOpened()):
        key = cv.waitKey(1)
        ret, frame = cam.read()
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        found, corners = cv.findChessboardCorners(
                        gray, grid, 
                        cv.CALIB_CB_ADAPTIVE_THRESH 
                        + cv.CALIB_CB_FAST_CHECK + 
                        cv.CALIB_CB_NORMALIZE_IMAGE)
        if(found):
            points3d.append(objectp3d)
            subcorners = cv.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
            points2d.append(subcorners)
            print(f"Found corners, saved @ index {cornerCount}")
            cornerCount += 1
            frame = cv.drawChessboardCorners(frame, grid, subcorners, found)
        cv.imshow("Output", frame)
        if(key == ord('q')): break
        if(key == ord('d')): 
            calibrate(image=gray, points2d=points2d, points3d=points3d)
            break
    cam.release()
    cv.destroyAllWindows()
    return 0
        

if(__name__ == "__main__"):
    ret = main()
    exit(ret)