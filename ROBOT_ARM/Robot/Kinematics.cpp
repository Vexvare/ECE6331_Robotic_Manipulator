#include "Kinematics.h"
#include "RobotConfig.h"
#include "JointTravelLimits.h"
#include <math.h>
#include <avr/pgmspace.h>

// Physical XYZ is in centimeters relative to the robot-corner origin (0,0),
// Z is height above paper, and Q angles are commanded servo degrees.
// Calibration source: remeasured pose tests + later GO physical observations.
// Paper scale measured as 95 mm / 10 grid squares => 0.95 cm/square.
// Grid-counted XY anchors were multiplied by 0.95; ruler-measured XY
// outside the graph bounds remain unchanged unless recorded on the makeshift
// lower grid: Y=-9 printed at -8.55 cm; Y=-10 marked 2 cm below,
// then further Y marks 1 cm apart. X there uses 1 cm spacing.
// 3 affected calibration anchors were corrected by -0.55 cm Y.
// This is approximate because the 2 cm gap was not precisely measured.
// All measured Z untouched.
// Measurement method for individual rows is documented below and in the audit.
//
// Offline calibration revision: a single constrained standard-DH refit was
// validated and FAILED to reproduce both elbow families accurately.
// Instead a DH-informed global trigonometric model was fitted robustly to 73
// real XYZ measurements (69 older anchors plus four newer GO observations),
// with two extra Z-only observations. The model is continuous and shared
// across both IK elbow families; its coefficients are not literal link lengths.
// Local residual anchors preserve validated poses and source lifting behavior.
// In a small, out-of-sample cross-validation study, the hybrid model reduced
// average held-out XYZ error, but its errors remain centimeters; no collision
// model or encoder feedback exists. The observed 30cm reach lacks a Q pose
// and therefore cannot be a pointwise fitting observation.
// Experimental GLOBAL model is enabled for now. See flag below for rollback.
// Historical anchors contain some contradictory/outlier readings.

//
static const float SIGN[4] = {1.0f, 1.0f, -1.0f, -1.0f};
static const float OFFSET_DEG[4] = {-2.546f, 20.724f, -127.845f, 167.088f};
static const float GRAPH_SHIFT[3] = {-2.827f, -1.997f, -7.950f};
static const float DEG_TO_RAD_F = 0.01745329252f;

// IK searches only within the trial-safe command range, even if the older
// calibration table includes measurements in the now-excluded elbow region.
static void clampIkToSafeLimits(Pose &p) {
    for (uint8_t j=0; j<JOINT_COUNT; ++j) {
        if (p.deg[j] < safeJointMinDeg(j)) p.deg[j] = safeJointMinDeg(j);
        if (p.deg[j] > CAL[j].maxDeg) p.deg[j] = CAL[j].maxDeg;
    }
}


struct Mat4 { float m[4][4]; };
static Mat4 identity4() {
    Mat4 t = {};
    for (uint8_t i=0;i<4;i++) t.m[i][i]=1.0f;
    return t;
}
static void appendDH(Mat4 &t, float theta, float a, float d, float alpha) {
    const float c=cosf(theta), s=sinf(theta), ca=cosf(alpha), sa=sinf(alpha);
    const float A[4][4] = {
        {c,-s*ca,s*sa,a*c}, {s,c*ca,-c*sa,a*s},
        {0,sa,ca,d}, {0,0,0,1}
    };
    Mat4 out = {};
    for(uint8_t r=0;r<4;r++) for(uint8_t k=0;k<4;k++)
        for(uint8_t j=0;j<4;j++) out.m[r][j] += t.m[r][k]*A[k][j];
    t=out;
}
CartesianPoint rawForwardKinematics(const Pose &pose) {
    float q[4];
    for(uint8_t i=0;i<4;i++) q[i]=(SIGN[i]*pose.deg[i]+OFFSET_DEG[i])*DEG_TO_RAD_F;
    Mat4 t=identity4();
    appendDH(t,q[0],0,11,1.57079632679f);
    appendDH(t,q[1],11.1f,0,0);
    appendDH(t,q[2],10.6f,0,0);
    appendDH(t,q[3],0,0,1.57079632679f);
    appendDH(t,pose.deg[J_WRIST_ROLL]*DEG_TO_RAD_F,0,16.1f,0);
    CartesianPoint p={t.m[0][3]+GRAPH_SHIFT[0],t.m[1][3]+GRAPH_SHIFT[1],t.m[2][3]+GRAPH_SHIFT[2]};
    return p;
}
// ===================================================================
// GLOBAL PHYSICAL-CENTIMETER MODEL: offline robust regression.
// Fitted simultaneously to both elbow configurations; no lookup targets
// are used as measurements. It retains the trigonometric structure of
// standard-DH planar reach and height with additional smooth harmonics.
// This is an empirical correction to DH, NOT identified literal DH geometry.
// Trial switch: change to 0 to return to the previous DH-baseline behavior.
#define USE_GLOBAL_FK 1

static const float G_BX = -4.65498219f;
static const float G_BY = -4.85581861f;
static const float G_BASE_OFFSET = -2.89898026f;
static const float G_SHOULDER_SCALE = 1.40000000f;
static const float G_ELBOW_SCALE = -0.81082525f;
static const float G_WRIST_SCALE = -1.07590747f;
static const float GLOBAL_COEFF[13][2] PROGMEM = {
    {-1.32599589f, +45.45253085f},
    {-4.50016233f, -11.31833582f},
    {-16.43461687f, +28.63592747f},
    {-0.64813888f, +15.66897526f},
    {+14.06380467f, -17.04367511f},
    {+0.19455365f, -6.65664894f},
    {+3.51395398f, -16.08716488f},
    {+26.45453226f, -6.61155973f},
    {-9.68492698f, -11.52768801f},
    {+17.24340492f, +19.45560753f},
    {+0.99329661f, -17.83687787f},
    {-4.15390843f, +6.45771597f},
    {-0.55372968f, +20.46661025f},
};
static CartesianPoint globalForwardKinematics(const Pose &pose) {
    const float sh=pose.deg[J_SHOULDER]*G_SHOULDER_SCALE*DEG_TO_RAD_F;
    const float el=pose.deg[J_ELBOW]*G_ELBOW_SCALE*DEG_TO_RAD_F;
    const float wr=pose.deg[J_WRIST_YAW]*G_WRIST_SCALE*DEG_TO_RAD_F;
    const float se=sh+el, sew=se+wr, sw=sh+wr;
    const float terms[13]={1.0f,
        cosf(sh),sinf(sh),cosf(se),sinf(se),cosf(sew),sinf(sew),
        cosf(el),sinf(el),cosf(wr),sinf(wr),cosf(sw),sinf(sw)};
    float reach=0.0f,height=0.0f;
    for(uint8_t k=0;k<13;k++) {
        const float cr=pgm_read_float(&GLOBAL_COEFF[k][0]);
        const float cz=pgm_read_float(&GLOBAL_COEFF[k][1]);
        reach+=cr*terms[k];
        height+=cz*terms[k];
    }
    const float bearing=(pose.deg[J_BASE]+G_BASE_OFFSET)*DEG_TO_RAD_F;
    CartesianPoint out={G_BX+reach*cosf(bearing),
                        G_BY+reach*sinf(bearing),height};
    return out;
}

// Local empirical residual correction. All positions now use real
// physical centimeters relative to the robot corner and jaw center.
// IMPORTANT: these local corrections do not validate the geometry in-between
// measured poses, and the solver still does NOT enforce actual gripper tilt.
// Only reasonably unobstructed, physically measured poses are used.
// The strongly ground-contacted / servo-stalled poses are excluded.
// A local residual model cannot fix an incorrect physical DH geometry.
// Re-measured calibration poses, one record per unique Q configuration.
// Recently verified GO poses above are approximate ruler observations;
// model predictions close to them should not be interpreted as guarantees.
// Identical-command repetitions are median-aggregated, except explicit user corrections.
// This table provides LOCAL measurements, not a globally validated robot model.
struct CalibrationAnchor { float q[5]; float xyz[3]; };
static const CalibrationAnchor ANCHORS[] PROGMEM = {
    // Oct 14: newer physical GO observations (grid XY, physical Z).
    {{47.100f,6.000f,-50.800f,-94.100f,-7.200f},{7.600f,6.650f,17.000f}}, // GO_5_5_15_T1 actual GRID(8,7),Z17
    {{44.200f,-2.400f,24.100f,-123.600f,-7.200f},{3.800f,2.850f,23.500f}}, // GO_5_5_15_T2 actual GRID(4,3),Z23.5
    {{-15.300f,-36.500f,-61.400f,-110.000f,-7.200f},{5.225f,-8.550f,4.500f}}, // GO_5_-5_5_T1 actual printed GRID(5.5,-9),Z4.5
    {{-17.000f,-54.300f,0.000f,-125.000f,-7.200f},{10.000f,-10.550f,6.000f}}, // GO_5_-5_5_T2 actual mock-grid (10,-10),Z6
    // October 14: physically measured positive-elbow poses. X/Y were
    // counted on 0.95 cm grid squares; Z measured directly in centimeters.
    // Original TARGETS differed from these positions; do NOT use targets
    // as calibration labels. The second reading is near shoulder -85 deg
    // and demonstrates a serious raw-DH mismatch, so extrapolate cautiously.
    {{63.200f,-67.600f,47.000f,-125.000f,-7.200f},{4.750f,11.400f,6.500f}}, // NEW DOWN at GRID(5,12,6.5)
    {{56.300f,-85.000f,69.000f,-100.000f,-7.200f},{11.400f,16.150f,9.500f}}, // NEW DOWN at GRID(12,17,9.5)
    {{85.600f,-70.000f,37.000f,-120.300f,-7.200f},{-1.900f,13.300f,6.350f}}, // PAIR-DOWN | GRID
    {{82.100f,-22.200f,-59.400f,-81.000f,-7.200f},{-0.950f,15.200f,8.000f}}, // VERIFIED GO physical measurement | GRID
    {{13.400f,-50.200f,-58.100f,-97.400f,-7.200f},{8.550f,-2.850f,0.500f}}, // GO: target (10,0,2) | GRID
    {{52.900f,-49.900f,-60.800f,-93.500f,-7.200f},{4.750f,5.700f,0.500f}}, // GO: target (7,7,2) | GRID
    {{47.600f,-33.900f,-52.300f,-95.600f,-7.200f},{7.125f,7.125f,5.000f}}, // GO: target (7,7,5) | GRID
    {{49.300f,-52.500f,-62.600f,-98.700f,-7.200f},{4.275f,4.275f,1.000f}}, // DEST_LOW_GO approx, 4.5 grid squares | GRID
    {{85.600f,-27.400f,-60.000f,-89.300f,-7.200f},{-1.900f,13.300f,6.500f}}, // PAIR-UP corrected | GRID
    // October 13: physical source-lift observations. X/Y were COUNTED in
    // 0.95cm graph squares; Z was read directly in real centimeters.
    // Not a vertical path: measured Y drifts substantially as joints lift.
    {{87.300f,-19.600f,-53.500f,-86.300f,-7.200f},{-1.900f,15.200f,10.000f}}, // SOURCE_MID_LIFT | GRID
    {{89.000f,-11.700f,-46.900f,-83.300f,-7.200f},{-1.900f,16.150f,14.250f}}, // SOURCE_HIGH_LIFT | GRID
    {{42.600f,-31.400f,-53.000f,-86.300f,-7.200f},{9.025f,7.600f,6.000f}}, // CHAT-E | GRID
    {{42.600f,-36.400f,-53.000f,-86.300f,-7.200f},{9.500f,7.362f,4.500f}}, // CHAT-L | GRID
    {{42.600f,-46.400f,-53.000f,-86.300f,-7.200f},{9.500f,6.650f,2.000f}}, // A2 | GRID
    {{42.600f,-41.400f,-53.000f,-86.300f,-7.200f},{9.500f,6.650f,3.000f}}, // A3 | GRID
    {{42.600f,-51.400f,-58.000f,-86.300f,-7.200f},{9.025f,6.175f,0.000f}}, // B4 | GRID
    {{42.600f,-26.400f,-53.000f,-86.300f,-7.200f},{9.500f,7.600f,7.000f}}, // E4 | GRID
    {{42.600f,-31.400f,-48.000f,-86.300f,-7.200f},{9.975f,8.075f,7.000f}}, // F2 | GRID
    {{42.600f,-31.400f,-43.000f,-86.300f,-7.200f},{10.450f,8.550f,7.500f}}, // F3 | GRID
    {{42.600f,-31.400f,-58.000f,-86.300f,-7.200f},{9.975f,6.650f,5.000f}}, // F4 | GRID
    {{42.600f,-31.400f,-63.000f,-86.300f,-7.200f},{7.600f,6.175f,4.500f}}, // F5 | GRID
    {{42.600f,-31.400f,-53.000f,-81.300f,-7.200f},{10.450f,8.550f,6.000f}}, // G2 | GRID
    {{42.600f,-31.400f,-53.000f,-91.300f,-7.200f},{8.075f,6.175f,5.500f}}, // G3 | GRID
    {{42.600f,-31.400f,-53.000f,-76.300f,-7.200f},{13.000f,10.000f,6.500f}}, // G4 | RULER
    {{42.600f,-31.400f,-53.000f,-96.300f,-7.200f},{6.650f,5.700f,6.000f}}, // G5 | GRID
    {{32.600f,-31.400f,-53.000f,-86.300f,-7.200f},{12.000f,5.000f,6.000f}}, // H2 | RULER
    {{52.600f,-31.400f,-53.000f,-86.300f,-7.200f},{6.650f,10.450f,5.500f}}, // H3 | GRID
    {{22.600f,-31.400f,-53.000f,-86.300f,-7.200f},{13.500f,1.000f,6.000f}}, // H4 | RULER
    {{62.600f,-31.400f,-53.000f,-86.300f,-7.200f},{4.275f,11.400f,6.000f}}, // H5 | GRID
    {{32.600f,-36.400f,-48.000f,-86.300f,-7.200f},{12.000f,5.000f,5.000f}}, // J2 | RULER
    {{52.600f,-26.400f,-58.000f,-86.300f,-7.200f},{6.650f,9.025f,6.500f}}, // J3 | GRID
    {{62.600f,-31.400f,-48.000f,-81.300f,-7.200f},{5.700f,13.300f,7.500f}}, // J4 | GRID
    {{22.600f,-26.400f,-53.000f,-91.300f,-7.200f},{12.000f,1.000f,7.500f}}, // J5 | RULER
    {{42.600f,-36.400f,-58.000f,-81.300f,-7.200f},{9.500f,7.600f,3.500f}}, // J6 | GRID
    {{80.600f,-27.400f,-60.000f,-89.300f,-7.200f},{-0.950f,12.825f,6.500f}}, // Base-only corrected | GRID
    {{85.600f,-32.400f,-60.000f,-89.300f,-7.200f},{-2.850f,11.400f,3.000f}}, // UP-03 | GRID
    {{85.600f,-22.400f,-60.000f,-89.300f,-7.200f},{-2.850f,10.925f,3.000f}}, // UP-04 | GRID
    {{85.600f,-27.400f,-65.000f,-89.300f,-7.200f},{-2.850f,10.450f,2.500f}}, // UP-05 | GRID
    {{85.600f,-27.400f,-55.000f,-89.300f,-7.200f},{-2.375f,12.350f,4.000f}}, // UP-06 | GRID
    {{85.600f,-27.400f,-60.000f,-94.300f,-7.200f},{-3.325f,9.025f,2.500f}}, // UP-07 | GRID
    {{85.600f,-27.400f,-60.000f,-84.300f,-7.200f},{-2.375f,11.875f,3.000f}}, // UP-08 | GRID
    {{80.600f,-70.000f,37.000f,-120.300f,-7.200f},{-2.375f,13.300f,5.500f}}, // DOWN-01 | GRID
    {{89.000f,-70.000f,37.000f,-120.300f,-7.200f},{-2.850f,13.775f,5.500f}}, // DOWN-02 | GRID
    {{85.600f,-75.000f,37.000f,-120.300f,-7.200f},{-1.425f,13.300f,3.500f}}, // DOWN-03 | GRID
    {{85.600f,-65.000f,37.000f,-120.300f,-7.200f},{-2.375f,13.775f,7.000f}}, // DOWN-04 | GRID
    {{85.600f,-70.000f,32.000f,-120.300f,-7.200f},{-2.375f,12.825f,4.500f}}, // DOWN-05 | GRID
    {{85.600f,-70.000f,42.000f,-120.300f,-7.200f},{-2.375f,13.775f,6.000f}}, // DOWN-06 | GRID
    {{85.600f,-70.000f,37.000f,-123.000f,-7.200f},{-2.375f,12.350f,5.000f}}, // DOWN-07 | GRID
    {{85.600f,-70.000f,37.000f,-115.300f,-7.200f},{-1.900f,14.725f,5.500f}}, // DOWN-08 | GRID
    {{-85.000f,-31.400f,-53.000f,-86.300f,-7.200f},{-3.000f,-25.550f,5.500f}}, // R-BA1 | RULER
    {{-45.000f,-31.400f,-53.000f,-86.300f,-7.200f},{8.500f,-20.050f,5.500f}}, // R-BA2 | RULER
    {{0.000f,-31.400f,-53.000f,-86.300f,-7.200f},{9.975f,-6.650f,5.500f}}, // R-BA3 | GRID
    {{45.000f,-31.400f,-53.000f,-86.300f,-7.200f},{8.550f,7.600f,5.500f}}, // R-BA4 | GRID
    {{85.000f,-31.400f,-53.000f,-86.300f,-7.200f},{-2.375f,13.300f,5.000f}}, // R-BA5 | GRID
    {{42.600f,-40.000f,-53.000f,-86.300f,-7.200f},{9.025f,6.650f,3.000f}}, // R-SH2 | GRID
    {{42.600f,0.000f,-53.000f,-86.300f,-7.200f},{9.025f,7.125f,16.500f}}, // R-SH3 | GRID
    {{42.600f,40.000f,-53.000f,-86.300f,-7.200f},{1.900f,2.375f,26.500f}}, // R-SH4 | GRID
    {{42.600f,-31.400f,-125.000f,-86.300f,-7.200f},{0.475f,0.000f,0.000f}}, // R-EL1 | GRID
    {{42.600f,-31.400f,-60.000f,-86.300f,-7.200f},{9.025f,6.650f,5.500f}}, // R-EL2 | GRID
    {{42.600f,-31.400f,0.000f,-86.300f,-7.200f},{12.500f,11.500f,17.500f}}, // R-EL3 | RULER
    {{42.600f,-31.400f,60.000f,-86.300f,-7.200f},{6.175f,7.600f,33.500f}}, // R-EL4 | GRID
    {{42.600f,-31.400f,125.000f,-86.300f,-7.200f},{-8.550f,-5.700f,36.000f}}, // R-EL5 | GRID
    {{42.600f,-31.400f,-53.000f,-120.000f,-7.200f},{1.425f,0.950f,6.500f}}, // R-YA1 | GRID
    {{42.600f,-31.400f,-53.000f,-60.000f,-7.200f},{16.000f,13.000f,9.000f}}, // R-YA2 | RULER
    {{42.600f,-31.400f,-53.000f,0.000f,-7.200f},{17.000f,16.000f,25.000f}}, // R-YA3 | RULER
    {{42.600f,-31.400f,-53.000f,60.000f,-7.200f},{13.000f,13.000f,35.500f}}, // R-YA4 | RULER
    {{62.100f,-44.100f,-47.700f,-88.700f,-7.200f},{7.125f,11.400f,2.500f}}, // PHYSICAL_GO_NEAR_7_11_2 (grid) | GRID
    {{-30.700f,-43.900f,-55.000f,-101.900f,-7.200f},{7.500f,-13.550f,2.500f}}, // PHYSICAL_GO_7_-7_3 (ruler/outside graph) | RULER
    {{90.000f,-21.900f,-51.700f,-85.200f,-7.200f},{-0.950f,14.725f,9.500f}}, // PHYSICAL_GO_SOURCE_T3 (approx grid) | GRID
};
// Measured residual corrections relative to the global harmonic baseline,
// NOT the raw DH diagnostic. Regenerate these if GLOBAL_COEFF or ANCHORS change.
static const float ANCHOR_GLOBAL_RESIDUAL[][3] PROGMEM = {
    {+1.0217043f, +0.5815442f, +0.1588802f},
    {-0.3135514f, +0.0021971f, -0.1764314f},
    {-0.5346797f, -0.2702202f, +0.3245707f},
    {+0.3033194f, -0.4992409f, +0.0865832f},
    {+0.6326555f, +0.8756567f, +0.3103037f},
    {+0.5061327f, +0.0684965f, +0.1808114f},
    {+0.3527231f, -0.5993956f, +0.8652577f},
    {+0.0184870f, +0.7286650f, +0.2695082f},
    {-0.2969772f, -0.4968702f, -0.1614479f},
    {+0.1723843f, -0.4475609f, +0.3194493f},
    {-0.0404049f, +0.2831542f, +0.0853031f},
    {+0.5049201f, +0.2833166f, +1.0964981f},
    {+0.5674749f, +1.0772407f, +0.9469464f},
    {+0.8783245f, +0.9126748f, +0.6956904f},
    {+1.3248603f, +0.0225310f, +0.5905650f},
    {-1.0911987f, +0.1921039f, +0.2857661f},
    {-0.4267289f, +0.1114104f, +0.1564463f},
    {+0.2024029f, -0.0782554f, -0.0512186f},
    {-0.1524990f, -0.3729113f, -0.1164509f},
    {+0.8138394f, +0.3487542f, -0.3106483f},
    {-0.7180836f, +0.1075143f, -0.2080576f},
    {-0.7304819f, +0.1778538f, +0.2982216f},
    {-0.7826356f, +0.2151865f, -0.2474259f},
    {+0.5072651f, -0.2195117f, +0.2102654f},
    {-1.1633361f, -0.1096873f, +0.5670928f},
    {-0.7331375f, +0.2562821f, -0.0405320f},
    {-0.9709264f, -0.3443068f, -0.0198753f},
    {+0.7626557f, +0.8310311f, +0.0041047f},
    {-1.3317488f, +0.0642225f, +0.5408317f},
    {-0.0213629f, +0.3434059f, +0.2857661f},
    {-1.1122195f, +0.6634286f, -0.2142339f},
    {+0.0801751f, -0.6162622f, +0.2857661f},
    {-0.7559500f, -0.3203450f, +0.2857661f},
    {-0.4631408f, +0.0914098f, -0.3222738f},
    {-0.6308066f, -0.1938882f, +0.2093016f},
    {-0.4051985f, -0.2587762f, +0.3630429f},
    {-0.2281632f, -0.1895616f, +0.5491282f},
    {-0.8773962f, -0.0247543f, -0.1137342f},
    {+0.0373028f, +0.8578837f, +0.9469464f},
    {-0.3689907f, -0.7170915f, -1.1125485f},
    {-0.3786822f, -1.2677561f, -4.0991209f},
    {-0.2565430f, -0.7891762f, -2.2896531f},
    {-0.0237167f, -0.7799045f, -2.3875610f},
    {-0.6764462f, -1.7840176f, -3.0086357f},
    {-0.0888370f, -1.7633198f, -2.7084995f},
    {-1.7477602f, -0.3186557f, +0.0152577f},
    {+0.5192553f, -0.2338525f, +0.0152577f},
    {+0.7352319f, -1.3215045f, -1.3780225f},
    {-0.0247348f, +0.6371469f, +0.7017426f},
    {-0.1093841f, -0.9737375f, -0.5428768f},
    {-0.1241372f, -0.1389195f, +0.0572044f},
    {-0.0681961f, -1.1271693f, -0.2269482f},
    {+0.2408429f, -0.0478803f, -0.5769818f},
    {+0.9511326f, -1.5084816f, -0.2142339f},
    {+0.2834720f, -0.9495085f, -0.2142339f},
    {-4.5440548f, -0.8232087f, -0.2142339f},
    {-1.0396907f, -0.4156916f, -0.2142339f},
    {-0.3584231f, -0.8606295f, -0.7142339f},
    {-0.7126138f, -0.4435775f, -0.4444674f},
    {-0.2748938f, +0.3948378f, +0.3134355f},
    {-2.5022358f, -0.2889010f, -0.4785953f},
    {+3.4382481f, +3.4512631f, -0.1920683f},
    {-0.1674963f, +0.0090042f, +1.0613650f},
    {-0.4101326f, +1.7724512f, -0.8123280f},
    {-0.5311219f, +3.0233067f, +1.3143863f},
    {-2.3394100f, +0.4473559f, -0.4311514f},
    {-1.8768067f, -0.8002740f, -0.4722886f},
    {+0.5259383f, +1.1437592f, +0.1797530f},
    {-4.1029890f, -0.5296355f, +0.7896699f},
    {-0.7677068f, +2.5604536f, -0.0871678f},
    {+2.3001475f, +0.3526044f, -0.8789925f},
    {+0.6952888f, -1.0806733f, -0.0007400f},
    {+2.6994072f, -0.2765189f, +0.5217164f},
};
// Old raw-DH residuals retained for one-line rollback of USE_GLOBAL_FK.
static const float ANCHOR_RAW_DH_RESIDUAL[][3] PROGMEM = {
    {+4.4254101f, +2.7381251f, +3.2969175f},
    {-0.4695042f, -1.4655417f, +9.8063374f},
    {+0.4505004f, -4.1056918f, -0.5907464f},
    {+2.0722395f, -4.7348196f, +1.9743068f},
    {+0.3041935f, +0.4613546f, +9.9067826f},
    {+11.3562268f, +14.2311837f, +21.9897318f},
    {-0.7521447f, +1.5140743f, +10.4016552f},
    {-0.8880391f, +2.1993113f, -0.9001093f},
    {-0.4663954f, -3.1238194f, -2.1957769f},
    {-0.6419983f, -2.2218380f, -2.1056576f},
    {+0.9544086f, +0.1074333f, -0.9333038f},
    {-0.6241393f, -1.9422765f, -1.4758005f},
    {-0.6849490f, +2.0656424f, -1.1355057f},
    {-0.3631923f, +3.1451473f, +0.7810373f},
    {+0.0188702f, +3.4922981f, +3.4414206f},
    {+0.2788897f, -0.1325936f, -0.1664047f},
    {+0.5900269f, -0.5083556f, -0.3367872f},
    {+0.5308437f, -1.2701106f, -0.1469793f},
    {+0.5154896f, -1.2830186f, -0.4935722f},
    {+0.4058304f, -1.4508734f, -1.2933760f},
    {+1.0058327f, +0.0792155f, -0.4723053f},
    {+0.8960733f, +0.0626040f, +1.2203541f},
    {+1.0653219f, +0.2805586f, +2.1435375f},
    {+1.5862436f, -0.7821651f, -1.5137949f},
    {-0.4095883f, -0.9383955f, -2.3191776f},
    {+0.6636705f, -0.0571137f, +0.1884193f},
    {+0.3888226f, -0.6665001f, -0.9014368f},
    {+2.2010803f, +0.5415945f, +1.1603384f},
    {+0.0354018f, -0.2406168f, -0.5148869f},
    {+1.7401857f, -0.5751305f, -0.1664047f},
    {-0.2307620f, +0.8555698f, -0.6664047f},
    {+2.1241169f, -2.1875913f, -0.1664047f},
    {-0.4454494f, +0.2959366f, -0.1664047f},
    {+1.2091503f, -0.8823919f, +0.5863962f},
    {+0.2986264f, +0.0626802f, -1.2776842f},
    {+0.1021376f, +0.6729002f, +2.1922722f},
    {+2.2483835f, -1.5946724f, -0.0857544f},
    {-0.1173744f, -0.8650727f, -1.3687210f},
    {-0.8820037f, +1.7814808f, -1.1355057f},
    {-1.6771464f, -0.1807299f, -3.4563436f},
    {-1.5804836f, +0.1377106f, -5.7797728f},
    {-1.5719557f, -0.2672901f, -5.3139915f},
    {-1.2208215f, +0.6159840f, -3.4123011f},
    {-1.9405854f, -0.8191700f, -5.0285568f},
    {-1.3297957f, -0.7535076f, -4.6199894f},
    {-2.4220159f, +1.7128716f, +9.5516558f},
    {-0.8817740f, +1.9137507f, +9.5516558f},
    {-0.1959028f, +2.1809301f, +8.7347736f},
    {-1.2956070f, +1.4271164f, +9.8144894f},
    {-1.2102740f, +1.1775560f, +7.9776664f},
    {-1.2379017f, +1.9007788f, +10.6356201f},
    {-1.2514815f, +0.3643112f, +8.3202095f},
    {-0.6961922f, +3.3983507f, +10.8778076f},
    {-0.8203809f, -8.4472797f, -0.6664047f},
    {+1.1213093f, -6.8974760f, -0.6664047f},
    {-2.3026600f, -3.9813666f, -0.6664047f},
    {+0.2214746f, -0.6086907f, -0.6664047f},
    {-1.5335350f, +0.3083544f, -1.1664047f},
    {+0.0523090f, -1.2730813f, -0.8704538f},
    {+3.2165880f, +1.8621492f, +2.9125395f},
    {+3.2964702f, +3.1693442f, +8.1261292f},
    {-2.2778885f, -2.6940515f, -6.5977163f},
    {+0.7854500f, -0.6567245f, -1.1411276f},
    {+1.8754377f, +2.1881790f, +16.7569275f},
    {-1.7323112f, +0.5725894f, +38.4043884f},
    {-10.9886322f, -8.1298533f, +40.3228989f},
    {-0.2009158f, -0.7965971f, +1.1011457f},
    {+2.1837654f, +1.0049171f, +5.9622555f},
    {-1.3462391f, +0.1965103f, +36.9350700f},
    {+2.3140755f, +3.6365890f, +60.0467758f},
    {+2.2483492f, +0.2905636f, -0.0902367f},
    {+1.0741863f, -5.4875143f, -1.6188536f},
    {+1.2179332f, +1.8999529f, +0.9814081f},
};
static_assert(sizeof(ANCHOR_GLOBAL_RESIDUAL)/sizeof(ANCHOR_GLOBAL_RESIDUAL[0]) ==
              sizeof(ANCHORS)/sizeof(ANCHORS[0]), "anchor residual mismatch");
static const uint8_t ANCHOR_COUNT = sizeof(ANCHORS)/sizeof(ANCHORS[0]);
static const float ANCHOR_SIGMA_DEG = 9.0f;
static CalibrationAnchor loadAnchor(uint8_t i) {
    CalibrationAnchor a;
    memcpy_P(&a, &ANCHORS[i], sizeof(a));
    return a;
}
static float anchorDistanceSquared(const Pose &pose, uint8_t index) {
    float d2=0.0f;
    CalibrationAnchor a=loadAnchor(index);
    for (uint8_t j=0;j<JOINT_COUNT;j++) {
        const float d=pose.deg[j]-a.q[j];
        d2+=d*d;
    }
    return d2;
}

// Coverage 1 at a measured pose, dropping quickly outside the observed
// neighborhoods. This is NOT a probabilistic accuracy/confidence guarantee.
float localCalibrationWeight(const Pose &pose) {
    float best=0.0f;
    for(uint8_t i=0;i<ANCHOR_COUNT;i++) {
        const float d2=anchorDistanceSquared(pose,i);
        const float w=expf(-0.5f*d2/(ANCHOR_SIGMA_DEG*ANCHOR_SIGMA_DEG));
        if(w>best) best=w;
    }
    return best;
}

// Empirical SOURCE LIFT corridor (physical centimeters): three measurements
// form a 1-D curve in joint space.  The ordinary local-anchor correction
// can create artificial downward dips between them; interpolate the observed
// *curve* instead, and use DH only for small motions off that curve.
// This is a local approximation, not a guarantee of Cartesian tracking.
static const float SOURCE_Q[3][5] = {
    {85.6f, -27.4f, -60.0f, -89.3f, -7.2f},
    {87.3f, -19.6f, -53.5f, -86.3f, -7.2f},
    {89.0f, -11.7f, -46.9f, -83.3f, -7.2f}
};
static const float SOURCE_XYZ[3][3] = {
    {-1.90f, 13.30f,  6.50f},
    {-1.90f, 15.20f, 10.00f},
    {-1.90f, 16.15f, 14.25f}
};

static float sourceCorridor(const Pose &q, CartesianPoint &estimate) {
    float minD2=1e20f;
    uint8_t segment=0;
    float fraction=0;
    for(uint8_t s=0; s<2; s++) {
        float dot=0.0f, length2=0.0f;
        for(uint8_t j=0;j<JOINT_COUNT;j++) {
            const float axis=SOURCE_Q[s+1][j]-SOURCE_Q[s][j];
            dot+=(q.deg[j]-SOURCE_Q[s][j])*axis;
            length2+=axis*axis;
        }
        float u=length2>0.0001f ? dot/length2 : 0.0f;
        u=fmaxf(0.0f,fminf(1.0f,u));
        float d2=0;
        for(uint8_t j=0;j<JOINT_COUNT;j++) {
            const float d=q.deg[j]-(SOURCE_Q[s][j]+u*(SOURCE_Q[s+1][j]-SOURCE_Q[s][j]));
            d2+=d*d;
        }
        if(d2<minD2) {minD2=d2;segment=s;fraction=u;}
    }
    // Most IK trials are nowhere near the source tower corridor.
    // Skip costly DH calculations unless this correction will be used.
    if(minD2>=400.0f) return minD2;
    Pose reference={};
    for(uint8_t j=0;j<JOINT_COUNT;j++)
        reference.deg[j]=SOURCE_Q[segment][j]+fraction*(SOURCE_Q[segment+1][j]-SOURCE_Q[segment][j]);
    CartesianPoint rawQ=rawForwardKinematics(q);
    CartesianPoint rawRef=rawForwardKinematics(reference);
    estimate.x=SOURCE_XYZ[segment][0]+fraction*(SOURCE_XYZ[segment+1][0]-SOURCE_XYZ[segment][0])+rawQ.x-rawRef.x;
    estimate.y=SOURCE_XYZ[segment][1]+fraction*(SOURCE_XYZ[segment+1][1]-SOURCE_XYZ[segment][1])+rawQ.y-rawRef.y;
    estimate.z=SOURCE_XYZ[segment][2]+fraction*(SOURCE_XYZ[segment+1][2]-SOURCE_XYZ[segment][2])+rawQ.z-rawRef.z;
    return minD2;
}

CartesianPoint forwardKinematics(const Pose &pose) {
    CartesianPoint p = USE_GLOBAL_FK ? globalForwardKinematics(pose)
                                      : rawForwardKinematics(pose);
    // Pick nearest four measured configurations in joint space. Restrict the
    // correction to a measured neighborhood; do not extrapolate to arbitrary poses.
    float bestDist[4] = {1e20f,1e20f,1e20f,1e20f};
    uint8_t bestIdx[4] = {0,0,0,0};
    for (uint8_t i=0; i<ANCHOR_COUNT; ++i) {
        float d2=anchorDistanceSquared(pose,i);
        for (uint8_t k=0;k<4;k++) if(d2<bestDist[k]) {
            for(uint8_t j=3;j>k;j--) {bestDist[j]=bestDist[j-1];bestIdx[j]=bestIdx[j-1];}
            bestDist[k]=d2;bestIdx[k]=i;break;
        }
    }
    CalibrationAnchor nearest=loadAnchor(bestIdx[0]);
    if (bestDist[0]<0.0001f) return {nearest.xyz[0],nearest.xyz[1],nearest.xyz[2]};
    // Keep the original physical DH reach in uncalibrated extended poses.
    // The observed 30 cm tip-down max reach has no recorded Q angles, and
    // the purely empirical global model underestimates reach in that region.
    // Therefore DO NOT extrapolate its limited high-positive-wrist data.
    if (USE_GLOBAL_FK && pose.deg[J_WRIST_YAW]>-20.0f &&
        bestDist[0]>634.0f) p=rawForwardKinematics(pose);
    // Do not apply local anchors outside about 20 commanded degrees.
    if (bestDist[0]>400.0f) return p;
    float sum=0,dx=0,dy=0,dz=0;
    for(uint8_t i=0;i<4;i++) {
        float w=expf(-0.5f*bestDist[i]/(ANCHOR_SIGMA_DEG*ANCHOR_SIGMA_DEG));
        if (w<0.0005f) continue;
        float correction[3];
        if (USE_GLOBAL_FK)
            memcpy_P(correction, ANCHOR_GLOBAL_RESIDUAL[bestIdx[i]], sizeof(correction));
        else
            memcpy_P(correction, ANCHOR_RAW_DH_RESIDUAL[bestIdx[i]], sizeof(correction));
        sum+=w; dx+=w*correction[0];
        dy+=w*correction[1];
        dz+=w*correction[2];
    }
    if(sum>0) {
        float fade=expf(-0.5f*bestDist[0]/(ANCHOR_SIGMA_DEG*ANCHOR_SIGMA_DEG));
        p.x+=fade*dx/sum; p.y+=fade*dy/sum; p.z+=fade*dz/sum;
    }
    // The specialized source model dominates within ~5 deg of the observed
    // lift curve and fades out gradually outside that corridor.
    CartesianPoint local;
    const float d2=sourceCorridor(pose,local);
    if(d2<400.0f) {
        const float d4=d2*d2;
        const float weight=1.0f/(1.0f+d4/10000.0f); // half blend at 10 deg
        p.x+=weight*(local.x-p.x);
        p.y+=weight*(local.y-p.y);
        p.z+=weight*(local.z-p.z);
    }
    return p;
}

ToolAxis predictedToolAxis(const Pose &pose) {
    // Use the same fitted DH parameters as forwardKinematics().
    float q[4];
    for(uint8_t i=0;i<4;i++)
        q[i]=(SIGN[i]*pose.deg[i]+OFFSET_DEG[i])*DEG_TO_RAD_F;
    Mat4 t=identity4();
    appendDH(t,q[0],0,11,1.57079632679f);
    appendDH(t,q[1],11.1f,0,0);
    appendDH(t,q[2],10.6f,0,0);
    appendDH(t,q[3],0,0,1.57079632679f);
    appendDH(t,pose.deg[J_WRIST_ROLL]*DEG_TO_RAD_F,0,16.1f,0);
    ToolAxis axis={t.m[0][2],t.m[1][2],t.m[2][2]};
    return axis;
}
bool pointOnGraph(const CartesianPoint &p) {
    // Legacy name retained for API compatibility. This checks a deliberately
    // generous coarse PHYSICAL search envelope, not the printed paper edges.
    // A ruler measurement showed about 30 cm positive X reach at Z=0 with
    // the jaw pointing down. Measured base center is near (-4.275,-4.275).
    // 39 cm radial / 45 cm vertical are generous numerical search bounds,
    // NOT certified mechanical reachability or collision safety.
    if(!isfinite(p.x)||!isfinite(p.y)||!isfinite(p.z)||
       p.z<0.0f || p.z>45.0f) return false;
    const float dx=p.x+4.275f, dy=p.y+4.275f;
    return dx*dx+dy*dy<=39.0f*39.0f;
}

static float distanceTo(const Pose &q,const CartesianPoint &target) {
    CartesianPoint a=forwardKinematics(q);
    float dx=a.x-target.x,dy=a.y-target.y,dz=a.z-target.z;
    return sqrtf(dx*dx+dy*dy+dz*dz);
}
static bool solve4(float a[4][5],float result[4]) {
    for(uint8_t k=0;k<4;k++) {
        uint8_t pivot=k;
        for(uint8_t r=k+1;r<4;r++) if(fabsf(a[r][k])>fabsf(a[pivot][k])) pivot=r;
        if(fabsf(a[pivot][k])<1e-7f) return false;
        if(pivot!=k) for(uint8_t j=0;j<5;j++){float x=a[k][j];a[k][j]=a[pivot][j];a[pivot][j]=x;}
        float inverse=1.0f/a[k][k];
        for(uint8_t j=k;j<5;j++) a[k][j]*=inverse;
        for(uint8_t r=0;r<4;r++) if(r!=k) {
            float scale=a[r][k];
            for(uint8_t j=k;j<5;j++) a[r][j]-=scale*a[k][j];
        }
    }
    for(uint8_t k=0;k<4;k++) result[k]=a[k][4];
    return true;
}
// Constrained, damped least-squares IK. The initial pose is kept if the
// correction cannot improve the model residual. This prevents losing a
// physically observed pose simply because the numerical Jacobian is poor.
static void refineBranch(Pose &q,const CartesianPoint &target,
                         float elbowMin,float elbowMax) {
    float bestError=distanceTo(q,target);
    // Physical measurements are roughly centimeter-accurate, so an enormous
    // refinement loop pursuing millimeters of MODEL residual is unnecessary.
    for(uint8_t iter=0;iter<14;iter++) {
        if(bestError<0.13f) return;
        const CartesianPoint p=forwardKinematics(q);
        const float e[3]={target.x-p.x,target.y-p.y,target.z-p.z};
        float J[3][4];
        for(uint8_t j=0;j<4;j++) {
            Pose t=q;
            const float upper=(j==J_ELBOW ? elbowMax : CAL[j].maxDeg);
            const float lower=(j==J_ELBOW ? elbowMin : safeJointMinDeg(j));
            t.deg[j]=fminf(upper,t.deg[j]+0.30f);
            const float h=t.deg[j]-q.deg[j];
            if(h<0.001f) {t.deg[j]=fmaxf(lower,q.deg[j]-0.30f);}
            const float actual=t.deg[j]-q.deg[j];
            if(fabsf(actual)<0.001f) {
                for(uint8_t c=0;c<3;c++) J[c][j]=0.0f;
                continue;
            }
            CartesianPoint v=forwardKinematics(t);
            J[0][j]=(v.x-p.x)/actual;
            J[1][j]=(v.y-p.y)/actual;
            J[2][j]=(v.z-p.z)/actual;
        }
        float system[4][5]={};
        for(uint8_t j=0;j<4;j++) {
            for(uint8_t k=0;k<4;k++)
                for(uint8_t c=0;c<3;c++) system[j][k]+=J[c][j]*J[c][k];
            system[j][j]+=0.08f; // DLS regularization near singularities
            for(uint8_t c=0;c<3;c++) system[j][4]+=J[c][j]*e[c];
        }
        float step[4];
        if(!solve4(system,step)) return;
        for(uint8_t j=0;j<4;j++) {
            if(step[j]>6.0f) step[j]=6.0f;
            if(step[j]<-6.0f) step[j]=-6.0f;
        }
        bool improved=false;
        // Backtrack if a finite-difference step jumps across calibration anchors.
        for(uint8_t trial=0;trial<3;trial++) {
            Pose next=q;
            const float factor=(trial==0?1.0f:(trial==1?0.5f:0.25f));
            for(uint8_t j=0;j<4;j++) {
                next.deg[j]=q.deg[j]+factor*step[j];
                float low=(j==J_ELBOW?elbowMin:safeJointMinDeg(j));
                float high=(j==J_ELBOW?elbowMax:CAL[j].maxDeg);
                if(next.deg[j]<low) next.deg[j]=low;
                if(next.deg[j]>high) next.deg[j]=high;
            }
            const float err=distanceTo(next,target);
            if(isfinite(err) && err+0.0005f<bestError) {
                q=next; bestError=err; improved=true; break;
            }
        }
        if(!improved) return;
    }
}

// FAST TWO-BRANCH INVERSE KINEMATICS
// ----------------------------------
// Search a small set of measured seeds on each side of the elbow (commanded
// elbow < 0 / >= 0) instead of refining 10-14 seeds and returning four
// nearly identical configurations. One candidate per branch at most.
// The nearest measured XYZ samples seed each branch. A geometric guess is
// available for regions with sparse data. We still return a best-effort
// bounded pose when the target is not accurately modeled/reachable.
//
// Elbow sign labels are servo-angle families, NOT proof of physical elbow
// geometry or correct gripper orientation. Never use residual alone as proof
// of a physically precise movement.
uint8_t inverseKinematics(const CartesianPoint &target,
                          IKCandidate *out,uint8_t capacity) {
    if(!out || capacity==0 || !isfinite(target.x) || !isfinite(target.y) ||
       !isfinite(target.z)) return 0;
    const uint8_t MAX_PER_FAMILY=2; // closest two physical calibration samples
    float anchorD2[2][MAX_PER_FAMILY];
    uint8_t anchorIdx[2][MAX_PER_FAMILY];
    for(uint8_t b=0;b<2;b++) for(uint8_t k=0;k<MAX_PER_FAMILY;k++) {
        anchorD2[b][k]=1e30f; anchorIdx[b][k]=0;
    }
    // Scan the flash-resident measured poses only ONCE to pick the two nearest
    // calibration samples for each elbow family. This also avoids a large
    // sorted 20-seed array on the Mega's limited RAM.
    for(uint8_t i=0;i<ANCHOR_COUNT;i++) {
        const CalibrationAnchor a=loadAnchor(i);
        const uint8_t branch=(a.q[J_ELBOW]>=0.0f) ? 1 : 0;
        // Historical negative-elbow poses outside our provisional safe range
        // cannot be used directly, but can still be clamped below.
        const float dx=target.x-a.xyz[0];
        const float dy=target.y-a.xyz[1];
        const float dz=target.z-a.xyz[2];
        const float d2=dx*dx+dy*dy+dz*dz;
        for(uint8_t k=0;k<MAX_PER_FAMILY;k++) if(d2<anchorD2[branch][k]) {
            for(uint8_t j=MAX_PER_FAMILY-1;j>k;j--) {
                anchorD2[branch][j]=anchorD2[branch][j-1];
                anchorIdx[branch][j]=anchorIdx[branch][j-1];
            }
            anchorD2[branch][k]=d2; anchorIdx[branch][k]=i;
            break;
        }
    }
    const float bearing=atan2f(target.y+4.5f,target.x+4.5f)*57.29577951f;
    const float base=fmaxf(safeJointMinDeg(J_BASE),
                           fminf(CAL[J_BASE].maxDeg,bearing));
    IKCandidate result[2]={};
    float scores[2]={1e30f,1e30f};
    bool found[2]={false,false};
    for(uint8_t branch=0;branch<2;branch++) {
        const float elbowMin=(branch==0?safeJointMinDeg(J_ELBOW):0.0f);
        const float elbowMax=(branch==0?-0.01f:CAL[J_ELBOW].maxDeg);
        // Two measured starting poses, then one geometry-guided fallback.
        for(uint8_t seed=0;seed<MAX_PER_FAMILY+1;seed++) {
            Pose q={};
            if(seed<MAX_PER_FAMILY) {
                if(anchorD2[branch][seed]>=1e29f) continue;
                const CalibrationAnchor a=loadAnchor(anchorIdx[branch][seed]);
                for(uint8_t j=0;j<JOINT_COUNT;j++) q.deg[j]=a.q[j];
            } else {
                q.deg[J_BASE]=base;
                q.deg[J_SHOULDER]=(branch==0?-30.0f:-65.0f);
                q.deg[J_ELBOW]=(branch==0?-55.0f:35.0f);
                q.deg[J_WRIST_YAW]=(branch==0?-90.0f:-115.0f);
                q.deg[J_WRIST_ROLL]=-7.2f;
            }
            clampIkToSafeLimits(q);
            q.deg[J_ELBOW]=fmaxf(elbowMin,fminf(elbowMax,q.deg[J_ELBOW]));
            refineBranch(q,target,elbowMin,elbowMax);
            const float error=distanceTo(q,target);
            if(!isfinite(error)) continue;
            const float coverage=localCalibrationWeight(q);
            const float score=error+0.50f*(1.0f-coverage);
            if(score<scores[branch]) {
                scores[branch]=score;
                result[branch].pose=q;
                result[branch].errorCm=error;
                found[branch]=true;
            }
        }
    }
    uint8_t count=0;
    // Output best-ranked result first, alternate elbow family second.
    const uint8_t first=(scores[0]<=scores[1]?0:1);
    const uint8_t second=1-first;
    if(found[first]) out[count++]=result[first];
    if(count<capacity && found[second]) out[count++]=result[second];
    return count;
}
