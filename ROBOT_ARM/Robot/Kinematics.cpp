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
// Experimental, bounded nonlinear DH refit (offline robust least-squares):
// four servo zero offsets, base-frame shift, and effective link lengths.
// Effective lengths differ <=0.7 cm from the supplied DH table, which may
// reflect tool-point or model mismatch, not literal link-length changes.
// On one held-out split, DH+local correction mean XYZ error improved only
// ~2.39 cm to ~2.28 cm. This is NOT a guarantee of physical accuracy.
// Local anchors remain essential. Calibration contains contradictory old
// sweeps (especially near source); IK residual is not actual error.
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
// Precomputed (measured XYZ - raw DH XYZ) for each anchor, in centimeters.
// Keeping residuals in program flash saves four DH matrix calculations per
// forward-kinematics evaluation. Generated offline with rawForwardKinematics()
// against the SAME fitted DH parameters above and the ANCHORS table.
// Recalculate these values if ANCHORS, SIGN, OFFSET_DEG, lengths or shifts change.
static const float ANCHOR_DH_RESIDUAL[][3] PROGMEM = {
    {+0.30419350f,+0.46135464f,+9.90678263f}, // new positive-elbow physical anchor 1
    {+11.35622683f,+14.23118367f,+21.98973179f}, // new positive-elbow physical anchor 2
    {-0.75214469f,+1.51407433f,+10.40165520f},
    {-0.88803905f,+2.19931126f,-0.90010929f},
    {-0.46639538f,-3.12381935f,-2.19577694f},
    {-0.64199829f,-2.22183800f,-2.10565758f},
    {+0.95440865f,+0.10743332f,-0.93330383f},
    {-0.62413931f,-1.94227648f,-1.47580051f},
    {-0.68494904f,+2.06564236f,-1.13550568f},
    {-0.36319232f,+3.14514732f,+0.78103733f},
    {+0.01887023f,+3.49229813f,+3.44142056f},
    {+0.27888966f,-0.13259363f,-0.16640472f},
    {+0.59002686f,-0.50835562f,-0.33678722f},
    {+0.53084373f,-1.27011061f,-0.14697933f},
    {+0.51548958f,-1.28301859f,-0.49357224f},
    {+0.40583038f,-1.45087337f,-1.29337597f},
    {+1.00583267f,+0.07921553f,-0.47230530f},
    {+0.89607334f,+0.06260395f,+1.22035408f},
    {+1.06532192f,+0.28055859f,+2.14353752f},
    {+1.58624363f,-0.78216505f,-1.51379490f},
    {-0.40958834f,-0.93839550f,-2.31917763f},
    {+0.66367054f,-0.05711365f,+0.18841934f},
    {+0.38882256f,-0.66650009f,-0.90143681f},
    {+2.20108032f,+0.54159451f,+1.16033840f},
    {+0.03540182f,-0.24061680f,-0.51488686f},
    {+1.74018574f,-0.57513046f,-0.16640472f},
    {-0.23076200f,+0.85556984f,-0.66640472f},
    {+2.12411690f,-2.18759131f,-0.16640472f},
    {-0.44544935f,+0.29593658f,-0.16640472f},
    {+1.20915031f,-0.88239193f,+0.58639622f},
    {+0.29862642f,+0.06268024f,-1.27768421f},
    {+0.10213757f,+0.67290020f,+2.19227219f},
    {+2.24838352f,-1.59467244f,-0.08575439f},
    {-0.11737442f,-0.86507273f,-1.36872101f},
    {-0.88200372f,+1.78148079f,-1.13550568f},
    {-1.67714643f,-0.18072987f,-3.45634365f},
    {-1.58048356f,+0.13771057f,-5.77977276f},
    {-1.57195568f,-0.26729012f,-5.31399155f},
    {-1.22082150f,+0.61598396f,-3.41230106f},
    {-1.94058537f,-0.81917000f,-5.02855682f},
    {-1.32979572f,-0.75350761f,-4.61998940f},
    {-2.42201591f,+1.71287155f,+9.55165577f},
    {-0.88177395f,+1.91375065f,+9.55165577f},
    {-0.19590282f,+2.18093014f,+8.73477364f},
    {-1.29560697f,+1.42711639f,+9.81448936f},
    {-1.21027398f,+1.17755604f,+7.97766638f},
    {-1.23790169f,+1.90077877f,+10.63562012f},
    {-1.25148153f,+0.36431122f,+8.32020950f},
    {-0.69619215f,+3.39835072f,+10.87780762f},
    {-0.82038093f,-8.44727974f,-0.66640472f},
    {+1.12130928f,-6.89747601f,-0.66640472f},
    {-2.30265999f,-3.98136663f,-0.66640472f},
    {+0.22147465f,-0.60869074f,-0.66640472f},
    {-1.53353500f,+0.30835438f,-1.16640472f},
    {+0.05230904f,-1.27308130f,-0.87045383f},
    {+3.21658802f,+1.86214924f,+2.91253948f},
    {+3.29647017f,+3.16934419f,+8.12612915f},
    {-2.27788854f,-2.69405150f,-6.59771633f},
    {+0.78544998f,-0.65672445f,-1.14112759f},
    {+1.87543774f,+2.18817902f,+16.75692749f},
    {-1.73231125f,+0.57258940f,+38.40438843f},
    {-10.98863220f,-8.12985325f,+40.32289886f},
    {-0.20091581f,-0.79659706f,+1.10114574f},
    {+2.18376541f,+1.00491714f,+5.96225548f},
    {-1.34623909f,+0.19651031f,+36.93507004f},
    {+2.31407547f,+3.63658905f,+60.04677582f},
    {+2.24834919f,+0.29056358f,-0.09023666f},
    {+1.07418633f,-5.48751431f,-1.61885357f},
    {+1.21793318f,+1.89995289f,+0.98140812f},
};
static_assert(sizeof(ANCHOR_DH_RESIDUAL)/sizeof(ANCHOR_DH_RESIDUAL[0]) ==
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
    CartesianPoint p = rawForwardKinematics(pose);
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
    // Do not correct outside roughly 20 degrees of a tested configuration.
    if (bestDist[0]>400.0f) return p;
    float sum=0,dx=0,dy=0,dz=0;
    for(uint8_t i=0;i<4;i++) {
        float w=expf(-0.5f*bestDist[i]/(ANCHOR_SIGMA_DEG*ANCHOR_SIGMA_DEG));
        if (w<0.0005f) continue;
        float correction[3];
        memcpy_P(correction, ANCHOR_DH_RESIDUAL[bestIdx[i]], sizeof(correction));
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
    // The physical workspace includes printed graph paper plus the ruler-marked
    // extension below printed Y=-9. Bounds describe the *measurement area*,
    // not the robot's reachable workspace (IK and servo limits are separate).
    const bool mock = p.y <= -10.55f;
    const float minX = mock ? -9.0f : -8.55f;
    const float maxX = mock ? 11.0f : 10.45f;
    return isfinite(p.x)&&isfinite(p.y)&&isfinite(p.z)&&
           p.x>=minX && p.x<=maxX &&
           p.y>=-26.0f && p.y<=16.15f && p.z>=0.0f;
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
