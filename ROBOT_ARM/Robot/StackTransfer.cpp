#include "StackTransfer.h"
#include "Kinematics.h"
#include "MotionPlanner.h"
#include "ArmController.h"
#include "Safety.h"
#include <math.h>

// Experimental, open-loop block transfer. Internal XYZ are PHYSICAL centimeters.
// Serial command parsing performs the grid-square -> cm conversion once.
// A cube is gripped at its CENTER. The machine has no object/position sensors.
// Preflight the entire single-cube route before ANY actuation for that cube.
// The vertical outbound and return paths use the same joint poses in reverse.
namespace {
constexpr float CUBE_CM = 2.54f;
constexpr float TRANSFER_CLEARANCE_CM = 4.0f;
constexpr float CRUISE_Z_CM = 3.0f*CUBE_CM - 0.5f*CUBE_CM + TRANSFER_CLEARANCE_CM; // 10.35
constexpr float VERTICAL_STEP_CM = 0.50f;
constexpr float HORIZONTAL_STEP_CM = 1.00f;
constexpr float MAX_MODEL_RESIDUAL_CM = 0.95f;
constexpr float MAX_STEP_JOINT_DEG = 14.0f;
constexpr float MAX_SEGMENT_XY_DEVIATION_CM = 1.2f;
constexpr float MAX_SEGMENT_Z_DEVIATION_CM = 0.85f;
constexpr uint8_t MAX_PATH_POSES = 96;
constexpr uint8_t STAGE_COUNT = 6;

enum Stage : uint8_t {
  APPROACH_SOURCE=0, DESCEND_PICKUP, LIFT_CUBE,
  TRANSFER_OVER, DESCEND_PLACE, RETRACT_EMPTY
};

// STATIC so we do not consume a large amount of Mega's small call stack.
Pose path[MAX_PATH_POSES];
Pose planInitialPose={};
uint8_t count = 0;
uint8_t stageEnd[STAGE_COUNT] = {};
uint8_t lastPlanCount = 0;

void printPoseAngles(const Pose &pose) {
  for(uint8_t j=0;j<JOINT_COUNT;j++) {
    if(j) Serial.print(' ');
    Serial.print(pose.deg[j],1);
  }
  Serial.println();
}

float maxJointDelta(const Pose &a, const Pose &b) {
  float m=0;
  for(uint8_t j=0;j<JOINT_COUNT;j++)
    m=fmaxf(m,fabsf(a.deg[j]-b.deg[j]));
  return m;
}

float sumJointDelta(const Pose &a, const Pose &b) {
  float sum=0;
  for(uint8_t j=0;j<JOINT_COUNT;j++)
    sum+=fabsf(a.deg[j]-b.deg[j]);
  return sum;
}

bool addPose(const Pose &p) {
  if(count>=MAX_PATH_POSES) {
    Serial.println(F("AUTO PLAN FAILED: waypoint buffer full."));
    return false;
  }
  path[count++]=p;
  return true;
}

void printTarget(const CartesianPoint &p) {
  Serial.print('(');Serial.print(p.x,2);Serial.print(',');
  Serial.print(p.y,2);Serial.print(',');Serial.print(p.z,2);Serial.print(')');
}

bool segmentModelOK(const Pose &a, const Pose &b,
                    const CartesianPoint &from, const CartesianPoint &to) {
  // These are MODEL checks, not actual collision/obstacle checks.
  // A joint-space motion between close IK waypoints need not be linear.
  for(uint8_t k=1;k<4;k++) {
    Pose between={};
    const float f=(float)k/4.0f;
    for(uint8_t j=0;j<JOINT_COUNT;j++)
      between.deg[j]=a.deg[j]+f*(b.deg[j]-a.deg[j]);
    const CartesianPoint observed=forwardKinematics(between);
    const CartesianPoint desired={from.x+f*(to.x-from.x),
                                  from.y+f*(to.y-from.y),
                                  from.z+f*(to.z-from.z)};
    if(!isfinite(observed.x)||!isfinite(observed.y)||!isfinite(observed.z) ||
       hypotf(observed.x-desired.x,observed.y-desired.y)>MAX_SEGMENT_XY_DEVIATION_CM ||
       fabsf(observed.z-desired.z)>MAX_SEGMENT_Z_DEVIATION_CM)
      return false;
  }
  return true;
}

// Choose a solution CONTINUOUS with the preceding configuration rather than
// independently selecting the lowest-residual IK branch at every point.
bool solveNext(const CartesianPoint &target, const Pose &previous,
               bool firstApproach, Pose &out) {
  if(!isfinite(target.x)||!isfinite(target.y)||!isfinite(target.z) ||
     !pointOnGraph(target)) {
    Serial.print(F("  Unsupported workspace target "));printTarget(target);
    Serial.println();return false;
  }
  IKCandidate candidates[4];
  const uint8_t n=inverseKinematics(target,candidates,4);
  int8_t best=-1;
  float bestScore=1e20f;
  const CartesianPoint previousPoint=forwardKinematics(previous);
  for(uint8_t i=0;i<n;i++) {
    const IKCandidate &c=candidates[i];
    const float step=maxJointDelta(previous,c.pose);
    const float cover=localCalibrationWeight(c.pose);
    if(!poseWithinJointLimits(c.pose,false)||!isfinite(c.errorCm)||
       c.errorCm>MAX_MODEL_RESIDUAL_CM) continue;
    if(!firstApproach && (step>MAX_STEP_JOINT_DEG ||
       !segmentModelOK(previous,c.pose,previousPoint,target))) continue;
    // No minimum coverage here: a path outside tested configurations can be
    // attempted, but the data quality is printed and its actual accuracy
    // remains unknown.  Ranking prefers nearby measured configurations.
    // Low cube pickups and placements have been physically more repeatable
    // with the negative-elbow branch.  This is a SOFT preference, not a
    // positional override: poor residuals and unsafe transitions still fail.
    const bool testedLowRegion = target.z <= 4.25f && (
        hypotf(target.x+1.90f,target.y-13.30f)<2.5f ||
        hypotf(target.x-4.75f,target.y-4.75f)<2.5f);
    const float branchPenalty = (testedLowRegion &&
        c.pose.deg[J_ELBOW] >= 0.0f) ? 2.0f : 0.0f;
    const float score=3.5f*c.errorCm+0.13f*step+
                      0.02f*sumJointDelta(previous,c.pose)+
                      1.5f*(1.0f-cover)+branchPenalty;
    if(score<bestScore) {bestScore=score;best=i;}
  }
  if(best<0) {
    Serial.print(F("  AUTO IK FAIL at "));printTarget(target);
    Serial.print(F(" candidate count="));Serial.println(n);
    for(uint8_t i=0;i<n;i++) {
      Serial.print(F("    IK "));Serial.print(i+1);
      Serial.print(F(" err="));Serial.print(candidates[i].errorCm,2);
      Serial.print(F(" cover="));Serial.print(localCalibrationWeight(candidates[i].pose),2);
      Serial.print(F(" delta="));Serial.println(maxJointDelta(previous,candidates[i].pose),1);
    }
    return false;
  }
  out=candidates[best].pose;
  if(localCalibrationWeight(out)<0.30f) {
    Serial.print(F("    Sparse calibration near "));
    printTarget(target);Serial.println();
  }
  return true;
}

bool appendTarget(const CartesianPoint &goal, bool firstApproach) {
  const Pose prev=(count?path[count-1]:planInitialPose);
  Pose candidate={};
  if(!solveNext(goal,prev,firstApproach,candidate)) return false;
  return addPose(candidate);
}

// Cartesian straight-line interpolation from a *planned* pose to a desired XYZ.
// A fixed XY path is used for cruise, fixed XY+changing Z for descent.
bool appendLine(float x0,float y0,float z0,
                float x1,float y1,float z1,float stepCm) {
  const float dx=x1-x0,dy=y1-y0,dz=z1-z0;
  const float length=sqrtf(dx*dx+dy*dy+dz*dz);
  const uint8_t n=(uint8_t)ceilf(length/stepCm);
  if(n==0) return true;
  if(n>MAX_PATH_POSES-count) {
    Serial.println(F("AUTO PLAN FAILED: too many Cartesian increments."));
    return false;
  }
  for(uint8_t i=1;i<=n;i++) {
    if(emergencyStopRequested()) {
      Serial.println(F("AUTO preflight canceled by X."));
      return false;
    }
    const float f=(float)i/(float)n;
    const CartesianPoint p={x0+f*dx,y0+f*dy,z0+f*dz};
    if(!appendTarget(p,false))return false;
  }
  return true;
}

// Reuse poses in reverse to make pickup ascent and destination retract
// follow exactly the same requested joint-space path as their descents.
bool appendReverse(uint8_t beforeDescent, uint8_t afterDescent) {
  if(afterDescent<=beforeDescent) return true;
  // The pose at [beforeDescent-1] is the starting elevated pose.
  if(beforeDescent==0) return false;
  for(int16_t index=(int16_t)afterDescent-2;
      index>=(int16_t)beforeDescent-1;--index) {
    if(!addPose(path[index]))return false;
  }
  return true;
}

bool planCube(float sx,float sy,float pickupZ,
              float dx,float dy,float dropZ,const Pose &startingPose,
              bool firstCube) {
  count=0;
  planInitialPose=startingPose;
  const float cruise=CRUISE_Z_CM;
  if(pickupZ<=0.1f||dropZ<=0.1f||pickupZ+0.5f*CUBE_CM>cruise||
     dropZ+0.5f*CUBE_CM>cruise) {
    Serial.println(F("AUTO: unsupported block heights."));return false;
  }
  const CartesianPoint sourceCruise={sx,sy,cruise};
  const CartesianPoint destCruise={dx,dy,cruise};
  if(!pointOnGraph(sourceCruise)||!pointOnGraph(destCruise)||
     !pointOnGraph({sx,sy,pickupZ})||!pointOnGraph({dx,dy,dropZ})) {
    Serial.println(F("AUTO: XYZ is outside configured workspace."));return false;
  }
  if(firstCube) {
    if(!appendTarget(sourceCruise,true))return false;
  } else {
    // Previous cube ends at destination cruise. Keep the empty gripper
    // elevated while returning over the source for the next pickup.
    if(!appendLine(dx,dy,cruise,sx,sy,cruise,HORIZONTAL_STEP_CM))return false;
  }
  stageEnd[APPROACH_SOURCE]=count;
  Serial.print(F("  Source approach: "));printTarget(sourceCruise);
  Serial.print(F(" | Q "));printPoseAngles(path[count-1]);

  const uint8_t beforePickup=count;
  if(!appendLine(sx,sy,cruise,sx,sy,pickupZ,VERTICAL_STEP_CM))return false;
  const uint8_t afterPickup=count;
  stageEnd[DESCEND_PICKUP]=count;
  Serial.print(F("  Pickup pose Q "));printPoseAngles(path[count-1]);
  if(!appendReverse(beforePickup,afterPickup))return false;
  stageEnd[LIFT_CUBE]=count;

  if(!appendLine(sx,sy,cruise,dx,dy,cruise,HORIZONTAL_STEP_CM))return false;
  stageEnd[TRANSFER_OVER]=count;

  const uint8_t beforePlace=count;
  if(!appendLine(dx,dy,cruise,dx,dy,dropZ,VERTICAL_STEP_CM))return false;
  const uint8_t afterPlace=count;
  stageEnd[DESCEND_PLACE]=count;
  Serial.print(F("  Placement pose Q "));printPoseAngles(path[count-1]);
  if(!appendReverse(beforePlace,afterPlace))return false;
  stageEnd[RETRACT_EMPTY]=count;

  lastPlanCount=count;
  Serial.print(F("  Planned "));Serial.print((unsigned int)count);
  Serial.println(F(" incremental poses (including reversed ascent/retract)."));
  const CartesianPoint finish=forwardKinematics(path[stageEnd[DESCEND_PLACE]-1]);
  Serial.print(F("  Model placement XYZ: "));printTarget(finish);
  Serial.println();
  return true;
}

bool executeRange(uint8_t first,uint8_t last,const char *stage) {
  Serial.print(F("AUTO stage: "));Serial.println(stage);
  for(uint8_t i=first;i<last;i++) {
    if(emergencyStopRequested()) {
      Serial.println(F("AUTO canceled by X before next waypoint."));
      return false;
    }
    if(!movePose(path[i])) {
      Serial.println(F("AUTO aborted: stage motion failed. Leave held cube in place."));
      return false;
    }
  }
  return true;
}

bool executeCube(uint8_t cubeNumber,uint8_t total) {
  Serial.print(F("AUTO running cube "));Serial.print((unsigned int)cubeNumber);
  Serial.print('/');Serial.println((unsigned int)total);
  // This checks the gripper's command completion, NOT whether a cube is held.
  openGripper();
  if(gripperUs!=GRIPPER_OPEN_US) {
    Serial.println(F("AUTO canceled: gripper did not finish opening."));return false;
  }
  uint8_t start=0;
  if(!executeRange(start,stageEnd[APPROACH_SOURCE],"approach source"))return false;
  start=stageEnd[APPROACH_SOURCE];
  if(!executeRange(start,stageEnd[DESCEND_PICKUP],"lower to cube center"))return false;
  closeGripper();
  if(gripperUs!=GRIPPER_CLOSE_US) {
    Serial.println(F("AUTO canceled: gripper close interrupted."));return false;
  }
  start=stageEnd[DESCEND_PICKUP];
  if(!executeRange(start,stageEnd[LIFT_CUBE],"vertical pickup lift"))return false;
  start=stageEnd[LIFT_CUBE];
  if(!executeRange(start,stageEnd[TRANSFER_OVER],"high Cartesian transfer"))return false;
  start=stageEnd[TRANSFER_OVER];
  if(!executeRange(start,stageEnd[DESCEND_PLACE],"lower onto destination"))return false;
  openGripper();
  if(gripperUs!=GRIPPER_OPEN_US) {
    Serial.println(F("AUTO canceled: gripper release interrupted."));return false;
  }
  start=stageEnd[DESCEND_PLACE];
  if(!executeRange(start,stageEnd[RETRACT_EMPTY],"retract empty gripper"))return false;
  Serial.print(F("AUTO attempted cube "));Serial.print((unsigned int)cubeNumber);
  Serial.print('/');Serial.println((unsigned int)total);
  return true;
}

bool validateReady(float sx,float sy,float dx,float dy) {
  if(!initialized || armState!=ArmState::IDLE) {
    Serial.println(F("AUTO refused: initialize, then leave the controller IDLE."));return false;
  }
  if(!isfinite(sx)||!isfinite(sy)||!isfinite(dx)||!isfinite(dy)||
     hypotf(sx-dx,sy-dy)<CUBE_CM+0.8f) {
    Serial.println(F("AUTO refused: invalid or overlapping tower coordinates."));return false;
  }
  return true;
}
}

// One automatic pickup/drop, using centers of source and destination cubes.
bool runSingleAutoTransfer(float sx,float sy,float pickupZ,
                           float dx,float dy,float dropZ,
                           bool preflightOnly) {
  if(!validateReady(sx,sy,dx,dy))return false;
  Serial.println(F("AUTO: complete single-cube transfer (physical cm)."));
  Serial.println(F("AUTO: planning full route, no motor actions yet..."));
  if(!planCube(sx,sy,pickupZ,dx,dy,dropZ,getCurrentPose(),true)) {
    Serial.println(F("AUTO plan failed; NO MOTOR ACTIONS issued."));return false;
  }
  if(preflightOnly) {
    Serial.println(F("AUTO CHECK PASSED. NO MOTOR ACTIONS issued."));return true;
  }
  Serial.println(F("AUTO: route preflight passed. Starting autonomous operation."));
  Serial.println(F("WARNING: no physical grasp feedback or geometric collision model."));
  const bool ok=executeCube(1,1);
  Serial.println(ok?F("AUTO complete (unverified physical placement)."):
                    F("AUTO stopped. Physical object state may be unknown."));
  return ok;
}

// Top-down source tower to bottom-up destination tower; no prompts between
// cubes. Each next cube is preplanned BEFORE its movement; a failure stops
// the entire sequence rather than trying to recover blindly.
bool runStackTransfer(float sourceX,float sourceY,uint8_t cubeCount,
                      float destinationX,float destinationY,bool preflightOnly) {
  if(!validateReady(sourceX,sourceY,destinationX,destinationY))return false;
  if(cubeCount<1||cubeCount>3) {
    Serial.println(F("STACK requires 1..3 cubes."));return false;
  }
  Pose simulated=getCurrentPose();
  Serial.println(preflightOnly ?
    F("STACK CHECK: checking full Cartesian paths; NO MOTION."):
    F("STACK: executing all cube transfers automatically."));
  for(uint8_t cube=0;cube<cubeCount;cube++) {
    const float pickupZ=(cubeCount-cube-0.5f)*CUBE_CM;
    const float dropZ=(cube+0.5f)*CUBE_CM;
    Serial.print(F("STACK cube "));Serial.print((unsigned int)(cube+1));
    Serial.print('/');Serial.print((unsigned int)cubeCount);
    Serial.print(F(" pickup: ("));Serial.print(sourceX,2);
    Serial.print(',');Serial.print(sourceY,2);Serial.print(',');
    Serial.print(pickupZ,2);Serial.print(F(") drop: ("));
    Serial.print(destinationX,2);Serial.print(',');
    Serial.print(destinationY,2);Serial.print(',');
    Serial.print(dropZ,2);Serial.println(')');
    if(!planCube(sourceX,sourceY,pickupZ,destinationX,destinationY,
                 dropZ,simulated,cube==0)) {
      Serial.println(F("STACK stopped: cube plan unavailable."));
      if(!preflightOnly)Serial.println(F("No further motor commands issued."));
      return false;
    }
    simulated=path[lastPlanCount-1];
    if(!preflightOnly && !executeCube(cube+1,cubeCount)) {
      Serial.println(F("STACK aborted. Inspect held object / arm before retry."));
      return false;
    }
  }
  Serial.println(preflightOnly ?
     F("STACK CHECK PASSED for ALL cubes. No motor actions issued."):
     F("STACK finished all cube transfer attempts. Physical stacking unverified."));
  return true;
}

// One shared workspace for mutually exclusive command planners on the Mega.
// No ownership transfer; do not call STACK while DEMO is running.
Pose *stackTransferDemoWorkspace(uint8_t &capacity) {
  capacity = MAX_PATH_POSES;
  return path;
}
