import numpy as np

# returns 3-tuple with angles (q1, q2, q3)
# orient is even angles like 0, 90, 180 etc, I think
def invKin(x: np.float64, z: np.float64, phi) -> tuple:
    L1 = 10.5
    L2 = 10.0
    L3 = 8.0
    xw = x - L3 * np.cos(phi)
    zw = z - L3 * np.sin(phi)
    c2 = -(xw**2 + zw**2 - L1**2 - L2**2) / (2 * L1 * L2)
    q2 = np.arccos(np.clip(c2, -1.0, 1.0))
    q1 = np.arctan2(zw, xw) - np.arctan2(L2*np.sin(q2), L1+L2*np.cos(q2))
    q3 = phi - q1 - q2
    return(q1, q2, q3)


def convert(angle) -> np.uint16:
    qmin = 500
    qmax = 2500
    deltaq = qmax - qmin    # this is 180 deg because datasheets said so
    usPerDeg = np.float64(deltaq / 180.0)
    deg = np.rad2deg(angle)
    return np.uint16(2500.0 - (abs(deg) * usPerDeg))

# takes the 3-tuple from above
# returns a 3-tuple of microsecons
def angleToMicros(angles: tuple) -> tuple:
    us0 = convert(angles[0])
    us1 = convert(angles[1] - np.pi/2)
    us2 = convert(angles[2])
    return (us0, us1, us2)

def posToMicros(x, z, phi) -> tuple:
    angles = invKin(x, z, phi)
    return angleToMicros(angles)

#[1550, 1650, 1700, 2000] 
if(__name__ == "__main__"):
    angles = invKin(15, 13, 2.1)
    print(angleToMicros(angles))