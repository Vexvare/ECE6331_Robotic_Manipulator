import numpy as np
import math

def isclose(x, y, rtol=1.e-5, atol=1.e-8):
    return abs(x-y) <= atol + rtol * abs(y)

def r2pry(R):
    yaw = 0.0
    if isclose(R[2,0],-1.0):
        pitch = math.pi/2.0
        roll = math.atan2(R[0,1],R[0,2])
    elif isclose(R[2,0],1.0):
        pitch = -math.pi/2.0
        roll = math.atan2(-R[0,1],-R[0,2])
    else:
        pitch = -math.asin(R[2,0])
        cos_theta = math.cos(pitch)
        roll = math.atan2(R[2,1]/cos_theta, R[2,2]/cos_theta)
        yaw = math.atan2(R[1,0]/cos_theta, R[0,0]/cos_theta)

    return np.rad2deg(pitch), np.rad2deg(roll), np.rad2deg(yaw)