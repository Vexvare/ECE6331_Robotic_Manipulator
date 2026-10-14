#include "AutoTransfer.h"
#include "Kinematics.h"
#include "MotionPlanner.h"
#include "ArmController.h"
#include "Safety.h"
#include <math.h>

namespace {
constexpr float CUBE_SIZE_CM=2.54f;
constexpr float CLEARANCE_CM=4.0f;
constexpr float DEST_X=4.75f, DEST_Y=4.75f; // (5,5) printed grid squares
constexpr float MAX_MODEL_RESIDUAL_CM=0.30f;
// Do not extrapolate far from tested joint configurations.
constexpr float MIN_COVERAGE=0.30f;
constexpr uint8_t STEPS=6;

float travel(const Pose &a,const Pose &b) {
  float sum=0;
  for(uint8_t j=0;j<JOINT_COUNT;j++) sum+=fabsf(a.deg[j]-b.deg[j]);
  return sum;
}
bool choose(const CartesianPoint &target,const Pose &from,Pose &out,
            uint8_t requested,uint8_t &count) {
  IKCandidate candidates[4];
  count=inverseKinematics(target,candidates,4);
  float best=1.0e9f; int bestIndex=-1;
  for(uint8_t i=0;i<count;i++) {
    const IKCandidate &c=candidates[i];
    const bool finiteError=isfinite(c.errorCm);
    const bool residualOK=finiteError && c.errorCm<=MAX_MODEL_RESIDUAL_CM;
    const bool limitsOK=poseWithinJointLimits(c.pose,false);
    const float coverage=localCalibrationWeight(c.pose);
    const bool coverageOK=isfinite(coverage) && coverage>=MIN_COVERAGE;
    Serial.print(F("  Candidate "));Serial.print(i+1);
    Serial.print(F(": error="));Serial.print(c.errorCm,2);
    Serial.print(F(" cm, coverage="));Serial.print(coverage,3);
    Serial.print(F(", limits="));Serial.print(limitsOK?F("OK"):F("FAIL"));
    Serial.print(F(", eligibility="));
    if(!residualOK) Serial.print(F("RESIDUAL "));
    if(!limitsOK) Serial.print(F("LIMITS "));
    if(!coverageOK) Serial.print(F("COVERAGE "));
    if(residualOK && limitsOK && coverageOK) Serial.print(F("PASS"));
    Serial.println();
    if(requested && (uint8_t)(i+1)!=requested) {
      Serial.println(F("    Not selected: optional solution number specifies a different branch."));
      continue;
    }
    if(!residualOK || !limitsOK || !coverageOK) continue;
    float score=travel(from,c.pose)+c.errorCm*25.0f;
    if(score<best) {best=score;bestIndex=i;}
  }
  if(bestIndex<0) {
    if(count==0) Serial.println(F("  IK returned ZERO candidates."));
    else Serial.println(F("  IK returned candidates, but NONE passed auto eligibility."));
    return false;
  }
  out=candidates[bestIndex].pose;
  Serial.print(F("  IK solution "));Serial.print(bestIndex+1);
  Serial.print(F("/"));Serial.print(count);
  Serial.print(F("; model residual cm="));Serial.print(candidates[bestIndex].errorCm,2);
  Serial.print(F("; coverage="));Serial.println(localCalibrationWeight(out),2);
  return true;
}
void printTarget(const CartesianPoint &p) {
 Serial.print('(');Serial.print(p.x,2);Serial.print(',');
 Serial.print(p.y,2);Serial.print(',');Serial.print(p.z,2);Serial.print(')');
}
}

// Elevated paths are automatic ONLY if eligible. Otherwise stop at a
// manually supervised checkpoint. Low-height pickup and placement are always
// manually positioned; the firmware has no actual jaw-center position sensing.
namespace {
enum TransferPhase : uint8_t {
  TRANSFER_IDLE,
  PAUSE_PICKUP,
  PAUSE_DEST_ELEVATED,
  PAUSE_PLACE,
  PAUSE_RETRACT
};
TransferPhase phase=TRANSFER_IDLE;
Pose upper[4];
CartesianPoint pickup, destination, pickupRaised, destRaised;
bool destinationAutoEligible=false;

void resetTransfer() {
  phase=TRANSFER_IDLE;
  destinationAutoEligible=false;
}

bool executeWaypoint(const Pose &p,const __FlashStringHelper *label) {
  Serial.print(F("AUTO: ")); Serial.println(label);
  if (!movePose(p)) {
    Serial.println(F("AUTO halted: movement failed/aborted. Inspect the arm and held block."));
    resetTransfer();
    return false;
  }
  return true;
}

void promptManual(const CartesianPoint &p,const __FlashStringHelper *label) {
  Serial.print(F("AUTO PAUSED: ")); Serial.println(label);
  Serial.print(F("Target CENTER of jaws at ")); printTarget(p);
  Serial.println(F(" cm. Move with known-safe Q commands; avoid the robot and table."));
  Serial.println(F("Check actual position visually; no collision or contact sensors."));
  Serial.println(F("Z S=status, Z X=cancel, Z C=confirm and continue."));
}
}

bool autoTransferActive() { return phase!=TRANSFER_IDLE; }

void printAutoTransferStatus() {
  switch(phase) {
    case TRANSFER_IDLE: Serial.println(F("AUTO: no active transfer.")); break;
    case PAUSE_PICKUP: promptManual(pickup,F("PICKUP: align open jaws with cube center")); break;
    case PAUSE_DEST_ELEVATED: promptManual(destRaised,F("DESTINATION APPROACH: move held cube above destination")); break;
    case PAUSE_PLACE: promptManual(destination,F("PLACE: set cube down with jaws around center")); break;
    case PAUSE_RETRACT: promptManual(destRaised,F("RETRACT: move empty gripper clear manually")); break;
  }
}

void cancelAutoTransfer() {
  if(phase==TRANSFER_IDLE) { Serial.println(F("AUTO: no active transfer.")); return; }
  resetTransfer();
  Serial.println(F("AUTO workflow canceled. Robot and gripper unchanged."));
}

void continueAutoTransfer() {
  if(!initialized || armState!=ArmState::IDLE || phase==TRANSFER_IDLE) {
    Serial.println(F("Z C refused: no active idle/initialized transfer."));return;
  }
  if(phase==PAUSE_PICKUP) {
    // Explicit operator assertion: tool centered around cube, jaw clear to close.
    Serial.println(F("AUTO: closing jaws at operator-confirmed pickup."));
    closeGripper();
    // Consume checkpoint before motion; a failure must never automatically retry.
    phase=TRANSFER_IDLE;
    if(!executeWaypoint(upper[1],F("lifting held cube to pickup approach"))) return;
    if(destinationAutoEligible) {
      if(!executeWaypoint(upper[2],F("moving held cube to raised destination"))) return;
      phase=PAUSE_PLACE;
      promptManual(destination,F("PLACE: align held cube at destination"));
    } else {
      phase=PAUSE_DEST_ELEVATED;
      Serial.println(F("AUTO: destination IK not calibrated; NO automatic transfer motion."));
      promptManual(destRaised,F("DESTINATION APPROACH: manually move held cube"));
    }
    return;
  }
  if(phase==PAUSE_DEST_ELEVATED) {
    phase=PAUSE_PLACE;
    promptManual(destination,F("PLACE: manually lower cube onto destination"));
    return;
  }
  if(phase==PAUSE_PLACE) {
    Serial.println(F("AUTO: releasing at operator-confirmed placement."));
    openGripper();
    if(destinationAutoEligible) {
      phase=TRANSFER_IDLE;
      if(!executeWaypoint(upper[3],F("retracting empty gripper"))) return;
      resetTransfer();
      Serial.println(F("AUTO complete (physical placement not sensor-verified)."));
    } else {
      phase=PAUSE_RETRACT;
      Serial.println(F("AUTO: no validated automatic retract path."));
      promptManual(destRaised,F("RETRACT: manually move empty gripper clear"));
    }
    return;
  }
  if(phase==PAUSE_RETRACT) {
    resetTransfer();
    Serial.println(F("AUTO complete by operator confirmation (not sensor-verified)."));
  }
}

void runAutoTransfer(float x,float y,float z,uint8_t requested) {
  if(autoTransferActive()) {
    Serial.println(F("AUTO already active. Use Z S, Z C or Z X."));return;
  }
  if(!initialized||armState!=ArmState::IDLE) {
    Serial.println(F("Z refused: initialize and finish/cancel other operations."));return;
  }
  pickup={x,y,z};
  destination={DEST_X,DEST_Y,CUBE_SIZE_CM/2};
  if(z<CUBE_SIZE_CM/2-0.1f || !pointOnGraph(pickup) || !pointOnGraph(destination)) {
    Serial.println(F("Z refused: block center outside paper or below supported cube height."));return;
  }
  pickupRaised={x,y,z+CLEARANCE_CM};
  destRaised={DEST_X,DEST_Y,CUBE_SIZE_CM/2+CLEARANCE_CM};
  if(!pointOnGraph(pickupRaised) || !pointOnGraph(destRaised)) {
    Serial.println(F("Z refused: raised waypoint outside workspace."));return;
  }
  Pose previous=getCurrentPose();
  uint8_t count=0;
  Serial.println(F("AUTO: pre-solving elevated pickup and destination waypoints."));
  Serial.print(F("Pickup approach ")); printTarget(pickupRaised); Serial.println();
  if(!choose(pickupRaised,previous,upper[0],requested,count)) {
    Serial.println(F("AUTO canceled BEFORE motion: pickup approach has no eligible IK pose."));return;
  }
  upper[1]=upper[0];
  Serial.print(F("Destination approach ")); printTarget(destRaised); Serial.println();
  destinationAutoEligible=choose(destRaised,upper[1],upper[2],0,count);
  if(destinationAutoEligible) upper[3]=upper[2];
  else Serial.println(F("AUTO: destination uncalibrated/unavailable; manual elevated fallback enabled."));

  Serial.println(F("WARNING: no geometric collision checking or measured servo position."));
  Serial.println(F("Check paths, keep physical power cutoff accessible."));
  openGripper();
  if(!executeWaypoint(upper[0],F("moving to raised pickup position"))) return;
  phase=PAUSE_PICKUP;
  promptManual(pickup,F("PICKUP: manually align jaws with cube center"));
}
