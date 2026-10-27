#include "DemoSequence.h"
#include "Kinematics.h"
#include "MotionPlanner.h"
#include "Safety.h"
#include "ArmController.h"
#include "Display.h"
#include <math.h>

// Four major arm movements per block. Each movement is a smooth quintic
// joint-space interpolation; it is NOT a straight Cartesian path.
// 1: approach pickup from above; 2: descend to pickup; 3: lift+transfer
// to the elevated destination; 4: descend to placement.
// The fifth block's special figurine operation is folded into the final
// block's pose, so it does not add a fifth arm stop.
// TRADEOFF: diagonal lift/cross and no separate post-release retraction.
// Without physical collision sensing, a four-move route cannot be guaranteed
// to clear the blocks; test dry-run and watch carefully with room to abort.
// IK is still calculated just before each movement; no full waypoint buffer.
#if defined(__AVR__)
extern "C" {
  extern char __heap_start;
  extern char *__brkval;
}
static int16_t demoFreeSram() {
  char marker;
  return (int16_t)(&marker - (__brkval ? __brkval : &__heap_start));
}
#endif

namespace {
struct BlockInstruction { float sx,sy,pickupZ,dx,dy,dropZ; };
// X/Y are grid squares. Pickup/drop Z values are physical centimeters.
static const BlockInstruction BLOCKS[5] = {
  {-2.0f, 15.0f, 6.00f, 6.0f, 6.0f, 0.50f}, // BLOCK 1 (-2, 15, 6)       --> (6, 6, 0.5)
  {-2.0f, 15.0f, 2.75f, 5.5f, 5.5f, 3.25f}, // BLOCK 2 (-2, 15, 2.75)    --> (5.5, 5.5, 3.25)
  {-2.0f, 14.0f, 0.25f, 5.0f, 5.0f, 5.0f}, // BLOCK 3 (-2, 14, 0.25)    --> (5, 5, 5)
  { 4.5f,-23.5f, 1.25f, 5.25f, 4.5f, 7.5f}, // BLOCK 4 (4.5, -23.5, 1.25) --> (5.25, 4.5, 7.0)
  {-5.0f,-27.0f, 1.00f, 5.35f, 4.25f, 10.45f} // BLOCK 5 (-5, -27, 1)      --> (5.35, 4.25, 10.45)
};
static const float SCALE=0.95f;
static const float FIRST_RULER_CM=-9.0f*SCALE-2.0f; // -10.55 cm
static const float MIN_CRUISE=10.35f;
static const float CLEARANCE=4.0f;
// Default = four major moves per block. If a completed block gets bumped
// during the next diagonal departure, enable this extra destination retract.
// IMPORTANT: enabling it adds a FIFTH move per block.
static const bool EXTRA_RETRACT_AFTER_RELEASE=false;
// Four arm poses per block, no redundant vertical or midpoint stops.
// These heights still keep the destination above the growing stack.
static const float ZERO_MOVE_CM=0.12f;
static const float MAX_APPROX_ERROR=9.0f;

// Only the CURRENT commanded (or, in CHECK, simulated) pose is retained.
static Pose cursor;
static uint8_t branch=1;
static uint8_t blockIndex=0;
static bool dryRun=false;
static uint8_t blockArmMoves=0;

static float xCm(float x,float y) { return x*(y<=-10.0f?1.0f:SCALE); }
static float yCm(float y) {
  if(y<=-10.0f) return FIRST_RULER_CM+(y+10.0f);
  if(y>=-9.0f) return y*SCALE;
  return -9.0f*SCALE+2.0f*(y+9.0f);
}
static const char *quadrantShort(float x,float y) {
  if(x==0.0f || y==0.0f) return "AXIS";
  return x>0.0f ? (y>0.0f ? "I" : "IV") : (y>0.0f ? "II" : "III");
}
static const __FlashStringHelper *quadrantLong(float x,float y) {
  if(x==0.0f || y==0.0f) return F("AXIS");
  return x>0.0f ? (y>0.0f?F("I (+,+)"):F("IV (+,-)")) :
                  (y>0.0f?F("II (-,+)"):F("III (-,-)"));
}
static void printPose(const Pose &p) {
  for(uint8_t i=0;i<JOINT_COUNT;i++) {
    Serial.print(p.deg[i],1);
    if(i+1<JOINT_COUNT)Serial.print(' ');
  }
  Serial.println();
}
static void printPoint(const CartesianPoint &p) {
  Serial.print('(');Serial.print(p.x,2);Serial.print(',');
  Serial.print(p.y,2);Serial.print(',');Serial.print(p.z,2);Serial.print(')');
}

// Picking a branch is based on the sign of the physical ELBOW servo command,
// NOT the candidate index (the solver's order may change between points).
// Reference pose favors a continuous joint-space branch.
static bool choosePose(const CartesianPoint &target,const Pose &reference,
                       Pose &selected,uint8_t &found,
                       const char *label,bool detailed) {
  if(!pointOnGraph(target)) {
    Serial.print(F("DEMO STOP: XYZ outside IK search bounds: "));
    printPoint(target);Serial.println();return false;
  }
  IKCandidate candidates[2] = {};
  found = inverseKinematics(target,candidates,2);
  if(detailed) {
    Serial.print(F("  "));Serial.print(label);Serial.print(F(" "));
    printPoint(target);
    Serial.print(F(" | IK solutions found: "));Serial.println(found);
    for(uint8_t i=0;i<found;i++) {
      Serial.print(F("    T"));Serial.print(i+1);
      Serial.print(candidates[i].pose.deg[J_ELBOW]<-0.1f ?
                   F(" [UP] Q ") : F(" [DOWN] Q "));
      printPose(candidates[i].pose);
      Serial.print(F("      model error cm="));Serial.print(candidates[i].errorCm,2);
      Serial.print(F(" coverage="));
      Serial.println(localCalibrationWeight(candidates[i].pose),2);
    }
  }
  int8_t best=-1;
  float bestScore=1.0e20f;
  for(uint8_t i=0;i<found;i++) {
    const IKCandidate &candidate=candidates[i];
    const bool matching = (branch==1) ?
       (candidate.pose.deg[J_ELBOW]<-0.1f) :
       (candidate.pose.deg[J_ELBOW]>=-0.1f);
    if(!matching || !isfinite(candidate.errorCm) ||
       candidate.errorCm>MAX_APPROX_ERROR ||
       !poseWithinJointLimits(candidate.pose,false))continue;
    float travel=0.0f;
    for(uint8_t j=0;j<JOINT_COUNT;j++)
      travel+=fabsf(reference.deg[j]-candidate.pose.deg[j]);
    const float score=3.0f*candidate.errorCm+0.005f*travel;
    if(score<bestScore){bestScore=score;best=(int8_t)i;}
  }
  if(best<0) {
    Serial.print(F("DEMO STOP: no usable "));
    Serial.print(branch==1?F("T1 elbow-UP"):F("T2 elbow-DOWN"));
    Serial.println(F(" pose; not switching branch."));
    return false;
  }
  selected=candidates[best].pose;
  if(detailed) {
    Serial.print(F("  Selected candidate T"));Serial.println(best+1);
    if(candidates[best].errorCm>0.9f ||
       localCalibrationWeight(selected)<0.20f)
      Serial.println(F("  WARNING: approximate/uncalibrated movement target."));
  }
  return true;
}

// Verify the important source/destination endpoint poses for the NEXT block.
// Does not change cursor or command motors. Intermediate waypoints are solved
// immediately before execution; if one fails, stop rather than skipping it.
static bool checkMajorTargets(const BlockInstruction &b,float srcZ,float dstZ) {
  Serial.println(F("DEMO: quick preflight of four key IK targets (NO MOTION)."));
  const float sx=xCm(b.sx,b.sy), sy=yCm(b.sy);
  const float dx=xCm(b.dx,b.dy), dy=yCm(b.dy);
  const CartesianPoint target[4] = {
    {sx,sy,srcZ},{sx,sy,b.pickupZ},{dx,dy,dstZ},{dx,dy,b.dropZ}
  };
  const char *name[4] = {"source approach","source pickup",
                          "destination approach","destination place"};
  Pose previous=cursor;
  uint8_t n=0;
  for(uint8_t i=0;i<4;i++) {
    Pose p={};
    if(!choosePose(target[i],previous,p,n,name[i],true))return false;
    previous=p;
  }
  return true;
}

// Execute a pose already solved. One IK solve is followed by one motion;
// there is no second redundant IK search during the movement.
static bool moveSolved(const Pose &next,uint8_t detected,
                       const CartesianPoint &target,const char *name,
                       const char *quad) {
  if(!dryRun && emergencyStopRequested()) {
    Serial.println(F("DEMO ABORT: X received."));return false;
  }
  if(!dryRun) {
    showDemoProgress(blockIndex+1,branch,detected,quad);
    Serial.print(F("DEMO MOVE "));Serial.print(name);Serial.print(' ');
    printPoint(target);Serial.println();
    if(!movePose(next)) {
      Serial.println(F("DEMO STOP: motion failed or aborted."));return false;
    }
    cursor=getCurrentPose();
  } else cursor=next;
  ++blockArmMoves;
  return true;
}

static void printJointSweepEstimate(const Pose &,const Pose &,const char *);

static bool goTo(float x,float y,float z,const char *name,
                 const char *quad,bool detailed=false,bool spin=false) {
  if(!dryRun && emergencyStopRequested())return false;
  const CartesianPoint target={x,y,z};
  const CartesianPoint current=forwardKinematics(cursor);
  const float dx=current.x-x,dy=current.y-y,dz=current.z-z;
  // Avoid a fake 'rise' on consecutive blocks already at clearance height.
  if(dx*dx+dy*dy+dz*dz<ZERO_MOVE_CM*ZERO_MOVE_CM)return true;
  Pose next={};
  uint8_t n=0;
  if(!choosePose(target,cursor,next,n,name,detailed))return false;
  if(spin) {
    // Rotate BEFORE descending, while high above the finished stack.
    // Keep T2 in its positive-elbow family rather than forcing a T1 pose.
    next.deg[J_WRIST_ROLL]=-90.0f;
    if(!poseWithinJointLimits(next,false))return false;
  }
  printJointSweepEstimate(cursor,next,name);
  return moveSolved(next,n,target,name,quad);
}

// Print a small amount of FK-based path information. These checks describe
// predicted tool motion ONLY, not link/body/cube collision clearance.
// Only a visual inspection can confirm real-world clearance.
static void printJointSweepEstimate(const Pose &from,const Pose &to,
                                    const char *name) {
  float lowest=1000.0f;
  const CartesianPoint a=forwardKinematics(from),b=forwardKinematics(to);
  float worstXY=0.0f;
  for(uint8_t k=1;k<=9;k++) {
    const float t=(float)k/10.0f;
    Pose p={};
    for(uint8_t j=0;j<JOINT_COUNT;j++)
      p.deg[j]=from.deg[j]+t*(to.deg[j]-from.deg[j]);
    const CartesianPoint c=forwardKinematics(p);
    if(!isfinite(c.x)||!isfinite(c.y)||!isfinite(c.z))continue;
    lowest=fminf(lowest,c.z);
    const float idealX=a.x+t*(b.x-a.x);
    const float idealY=a.y+t*(b.y-a.y);
    const float drift=hypotf(c.x-idealX,c.y-idealY);
    worstXY=fmaxf(worstXY,drift);
  }
  Serial.print(F("  Modeled sweep "));Serial.print(name);
  Serial.print(F(": min Z="));Serial.print(lowest,1);
  Serial.print(F(" cm, max XY bend="));Serial.print(worstXY,1);
  Serial.println(F(" cm. NOT collision clearance."));
}

static bool runBlock(uint8_t index) {
  blockIndex=index;
  blockArmMoves=0;
  const BlockInstruction &b=BLOCKS[index];
  const float sx=xCm(b.sx,b.sy),sy=yCm(b.sy);
  const float dx=xCm(b.dx,b.dy),dy=yCm(b.dy);
  const float srcCruise=fmaxf(MIN_CRUISE,b.pickupZ+CLEARANCE);
  const float dstCruise=fmaxf(srcCruise,b.dropZ+CLEARANCE);
  const char *sourceQuad=quadrantShort(b.sx,b.sy);
  const char *destQuad=quadrantShort(b.dx,b.dy);

  Serial.print(F("\n==== DEMO BLOCK "));Serial.print(index+1);
  Serial.println(F(" / 5 ===="));
  Serial.print(F("Pickup GRID: "));Serial.print(b.sx,2);Serial.print(' ');
  Serial.print(b.sy,2);Serial.print(F(" Q"));Serial.println(quadrantLong(b.sx,b.sy));
  Serial.print(F("Drop GRID: "));Serial.print(b.dx,2);Serial.print(' ');
  Serial.print(b.dy,2);Serial.print(F(" Q"));Serial.println(quadrantLong(b.dx,b.dy));
  Serial.print(F("Pickup / place Z cm: "));
  Serial.print(b.pickupZ,2);Serial.print(F(" / "));Serial.println(b.dropZ,2);
  if(!checkMajorTargets(b,srcCruise,dstCruise)) {
    Serial.println(F("DEMO: key-pose preflight failed; no movement for this block."));
    return false;
  }
  if(!dryRun) {
    if(emergencyStopRequested()) return false;
    openGripper();
    if(gripperUs!=GRIPPER_OPEN_US)return false;
  }

  // 1/4: elevated approach over the source tower. Leaving the PREVIOUS
  // destination is diagonal (no extra destination retract). Check visually.
  if(!goTo(sx,sy,srcCruise,"1/4 source above",sourceQuad,true))return false;

  // 2/4: descend at a fixed X/Y to the source block center.
  if(!goTo(sx,sy,b.pickupZ,"2/4 source pickup",sourceQuad,true))return false;
  if(!dryRun) {
    Serial.println(F("DEMO: closing gripper (grasp not sensor-verified)."));
    closeGripper();
    if(gripperUs!=GRIPPER_CLOSE_US)return false;
  }

  // 3/4: a SINGLE smooth diagonal LIFT + TRANSLATE to the destination
  // clearance position. This eliminates the extra source lift and midpoint
  // stops. It is not a Cartesian line and may clash with nearby blocks.
  if(!goTo(dx,dy,dstCruise,"3/4 lift and cross",destQuad,true,index==4))return false;

  // 4/4: lower at the destination X/Y, with wrist already oriented for
  // the camera on block 5. The figurine turn is NOT a separate motion.
  if(index==4) {
    // Original camera pose (Q 49 -2.7 -55.5 -104.3 -90) is an
    // experimentally tested T1 pose. For T2, preserve the T2 elbow
    // solution and apply only wrist roll = -90 to keep its branch.
    if(branch==1) {
      const Pose show={{49.0f,-2.7f,-55.5f,-104.3f,-90.0f}};
      Pose calculated={};uint8_t found=0;
      const CartesianPoint drop={dx,dy,b.dropZ};
      if(!choosePose(drop,cursor,calculated,found,"final figurine",true))return false;
      bool nearby=true;
      for(uint8_t j=0;j<4;j++)
        if(fabsf(show.deg[j]-calculated.deg[j])>4.0f)nearby=false;
      if(nearby && poseWithinJointLimits(show,false)) {
        Serial.println(F("DEMO: combining measured Captain America Q and placement."));
        printJointSweepEstimate(cursor,show,"4/4 figurine place+turn");
        if(!moveSolved(show,found,drop,"4/4 figurine place+turn",destQuad))return false;
      } else if(!goTo(dx,dy,b.dropZ,"4/4 figurine place+turn",
                           destQuad,true,true))return false;
    } else if(!goTo(dx,dy,b.dropZ,"4/4 T2 figurine place+turn",
                         destQuad,true,true))return false;
  } else {
    if(!goTo(dx,dy,b.dropZ,"4/4 destination place",destQuad,true))return false;
  }
  if(!dryRun) {
    Serial.println(F("DEMO: opening gripper (release not sensor-verified)."));
    openGripper();
    if(gripperUs!=GRIPPER_OPEN_US)return false;
  }
  if(EXTRA_RETRACT_AFTER_RELEASE) {
    Serial.println(F("DEMO: optional extra empty-gripper retract (fifth arm move)."));
    if(!goTo(dx,dy,dstCruise,"5/5 optional destination retract",destQuad,true,
             index==4))return false;
  }
  Serial.print(F("DEMO arm movements for block "));
  Serial.print(index+1);Serial.print(F(": "));Serial.println(blockArmMoves);
  if(!EXTRA_RETRACT_AFTER_RELEASE)
    Serial.println(F("CAUTION: direct diagonal departure; no empty-gripper retract."));
  Serial.print(F("DEMO object "));Serial.print(index+1);
  Serial.println(dryRun ? F(" dry-run route valid (IK only).") :
                          F(" movement attempted; placement not sensed."));
  return true;
}
} // anonymous namespace

bool runFiveObjectDemo(uint8_t selectedBranch,bool checkOnly) {
  if(selectedBranch!=1 && selectedBranch!=2) {
    Serial.println(F("DEMO: use DEMO 1 or DEMO 2."));return false;
  }
  if(!initialized || armState!=ArmState::IDLE) {
    Serial.println(F("DEMO: initialize with I and leave arm IDLE."));return false;
  }
  branch=selectedBranch;
  dryRun=checkOnly;
  cursor=getCurrentPose();
#if defined(__AVR__)
  const int16_t freeBytes=demoFreeSram();
  Serial.print(F("DEMO free SRAM: "));Serial.print(freeBytes);
  Serial.println(F(" bytes"));
  if(freeBytes<900) {
    Serial.println(F("DEMO STOP: insufficient SRAM headroom for IK."));
    return false;
  }
#endif
  Serial.println(checkOnly ?
    F("DEMO CHECK: sequential simulated IK; absolutely NO motor movement.") :
    F("DEMO ONLINE: preflight next block, then solve/move one waypoint at a time."));
  Serial.print(F("Selected family: T"));Serial.print(branch);
  Serial.println(branch==1 ? F(" elbow-UP") : F(" elbow-DOWN"));
  Serial.println(F("X/Y grid squares; Z physical cm. FK/IK use physical cm."));
  if(!checkOnly)clearDemoSummary();
  for(uint8_t b=0;b<5;b++) {
    if(!runBlock(b)) {
      Serial.print(F("DEMO HALTED at block "));Serial.println(b+1);
      Serial.println(F("No further motor instructions will be issued."));
      Serial.println(F("Check whether an object remains in the gripper."));
      return false;
    }
  }
  if(checkOnly) {
    Serial.println(F("DEMO CHECK PASSED: IK endpoints, NOT collision clearance; NO MOTORS MOVED."));
    Serial.println(F("Online DEMO will solve each step again as it executes."));
    return true;
  }
  Serial.println(F("DEMO: returning to calibrated home."));
  const Pose home={{0.0f,0.0f,0.0f,0.0f,0.0f}};
  if(!movePose(home)) {
    Serial.println(F("DEMO home return aborted."));return false;
  }
  moveGripper(GRIPPER_CENTER_US);
  Serial.println(F("=== FIVE-OBJECT DEMO COMPLETE (COMMANDS ONLY) ==="));
  Serial.println(F("5 transfers attempted; grasp and tower height not sensed."));
  Serial.println(F("Estimated top = 13.27 cm if final object is cube-sized."));
  Serial.println(F("Actual figurine/tower height requires measurement."));
  showDemoSummary(5,13.27f,branch);
  return true;
}
