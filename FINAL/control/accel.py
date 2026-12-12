import numpy as np
import time
from matplotlib import pyplot as plt

# implements the cubic acceleration position function
# https://www.solomotorcontrollers.com/blog/motion-planning-servo-drives/
def cubicAccel(qi: np.uint16, 
               qf: np.uint16,
               t: np.float128,
               dur: np.float128) -> np.uint16:
    dp: np.float128 = np.float128(qi - qf)
    term0: np.float128 = qi
    term1: np.float128 = ((-3.0) * dp * (t**2)) / (dur**2)
    term2: np.float128 = (2.0 * (dp) * (t**3)) / (dur**3)
    return np.uint16(term0 + term1 + term2)


if(__name__ == "__main__"):
    DURATION: np.float128 = 12.0 # seconds
    qi: np.uint16 = 500
    qf: np.uint16 = 1200
    pts = 20      # pts/sec
    step = DURATION/pts
    tMax = int(DURATION / step)
    qis: list = [2000, 0, 6000]
    qfs: list = [10, 3500, 200]
    pos: list = [[], [], []]
    for i in range(0, len(qis)):
        qprev: np.uint16 = 0
        for j in range(0, pts):
            q = cubicAccel(qis[i], qfs[i], j*step, DURATION)
            qtemp: np.int32 = np.uint32(q)
            qftemp: np.int32 = np.uint32(qf)
            if(abs(qtemp - qftemp) > 15): 
                pos[i].append(q)
                qprev = q
            else:
                pos[i].append(qprev)
    plt.scatter(np.arange(0, len(pos[0])), pos[0])
    plt.scatter(np.arange(0, len(pos[1])), pos[1])
    plt.scatter(np.arange(0, len(pos[2])), pos[2])
    print(f"Deltas: p0 -> {abs(pos[0][-1]-qfs[0])}", end="\n")
    print(f"        p1 -> {abs(pos[1][-1]-qfs[1])}", end="\n")
    print(f"        p2 -> {abs(pos[2][-1]-qfs[2])}", end="\n")
    print(len(pos[0]))
    print(len(pos[1]))
    print(len(pos[2]))
    plt.show()