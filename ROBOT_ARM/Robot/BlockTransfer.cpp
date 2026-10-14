#include "BlockTransfer.h"
#include "Kinematics.h"
#include "ArmController.h"
#include <math.h>

namespace {
constexpr float CUBE_CM = 2.54f;
constexpr float APPROACH_CLEARANCE_CM = 4.0f;
constexpr float DROP_X = 4.75f; // 5 printed grid squares
constexpr float DROP_Y = 4.75f; // 5 printed grid squares
constexpr float PAPER_X_MIN = -8.55f;
constexpr float PAPER_X_MAX = 10.45f;
constexpr float PAPER_Y_MIN = -26.0f; // extends into ruler-marked mock grid
constexpr float PAPER_Y_MAX = 16.15f;

enum class Stage : uint8_t {
  INACTIVE, PICK_APPROACH, PICK_CENTER, PICK_GRIPPED,
  PICK_LIFTED, DROP_APPROACH, DROP_CENTER, RELEASED
};
Stage stage = Stage::INACTIVE;
CartesianPoint pickup = {0,0,0};
CartesianPoint destination = {DROP_X,DROP_Y,CUBE_CM/2};

void printPoint(const CartesianPoint &p) {
  Serial.print(p.x,2); Serial.print(' ');
  Serial.print(p.y,2); Serial.print(' ');
  Serial.println(p.z,2);
}
void promptFor(const CartesianPoint &p) {
  Serial.print(F("Target XYZ physical cm: ")); printPoint(p);
  Serial.print(F("Solve with grid XY: N "));
  const bool belowMock=(p.y<=-10.55f);
  float gridY;
  if (belowMock) gridY=-10.0f+(p.y+10.55f);
  else if(p.y>=-8.55f) gridY=p.y/0.95f;
  else gridY=-9.0f+(p.y+8.55f)/2.0f;
  Serial.print(belowMock?p.x:p.x/0.95f,2);Serial.print(' ');
  Serial.print(gridY,2);Serial.print(' ');
  Serial.println(p.z,2);
  Serial.println(F("Then T <candidate>, V, Y; repeat V/Y only after checking clearance."));
  Serial.println(F("Use F and RULER to check actual jaw-center coordinates."));
  Serial.println(F("When jaw center is physically verified, send U to proceed."));
}
CartesianPoint elevated(const CartesianPoint &p) {
  CartesianPoint out=p; out.z+=APPROACH_CLEARANCE_CM; return out;
}
void stagePrompt() {
  switch(stage) {
    case Stage::PICK_APPROACH:
      Serial.println(F("TRANSFER 1/6: PICKUP APPROACH. Open jaws using O first."));
      promptFor(elevated(pickup)); break;
    case Stage::PICK_CENTER:
      Serial.println(F("TRANSFER 2/6: PICKUP CENTER. Keep jaws OPEN."));
      promptFor(pickup); break;
    case Stage::PICK_GRIPPED:
      Serial.println(F("TRANSFER 3/6: LIFT HELD CUBE. Verify cube is secure."));
      promptFor(elevated(pickup)); break;
    case Stage::PICK_LIFTED:
      Serial.println(F("TRANSFER 4/6: ABOVE DROP. Keep the cube clear of base/stack."));
      promptFor(elevated(destination)); break;
    case Stage::DROP_APPROACH:
      Serial.println(F("TRANSFER 5/6: LOWER HELD CUBE TO DROP CENTER."));
      promptFor(destination); break;
    case Stage::DROP_CENTER:
      Serial.println(F("TRANSFER 6/6: RELEASE STAGE. Check block is supported."));
      Serial.println(F("U opens jaws; verify block is resting at grid (5,5).")); break;
    case Stage::RELEASED:
      Serial.println(F("Released. Retract jaw center clear of cube using N/T/V/Y."));
      promptFor(elevated(destination)); break;
    default: Serial.println(F("No transfer. Start with B x y z.")); break;
  }
}
}

bool blockTransferActive() {return stage != Stage::INACTIVE;}

void beginBlockTransfer(float x,float y,float z) {
  if (stage != Stage::INACTIVE) {
    Serial.println(F("Transfer already active. Use U or B X to cancel.")); return;
  }
  if (!initialized || armState != ArmState::IDLE) {
    Serial.println(F("Initialize and finish previous object operations first.")); return;
  }
  CartesianPoint p={x,y,z};
  const bool mock=(y <= -10.55f);
  const float minX=mock ? -9.0f : PAPER_X_MIN;
  const float maxX=mock ? 11.0f : PAPER_X_MAX;
  const bool onPaper= x>=minX && x<=maxX &&
      y>=PAPER_Y_MIN && y<=PAPER_Y_MAX;
  // z is block center, so paper-level cube center must be >= half cube height.
  if (!isfinite(x)||!isfinite(y)||!isfinite(z)||!onPaper||
      z < CUBE_CM/2.0f || !pointOnGraph(p)) {
    Serial.println(F("B rejected: x/y grid beyond paper bounds or cube-center z<1.27 cm.")); return;
  }
  pickup=p;
  // Single block at ground level for first integration test; no stack tracking yet.
  destination={DROP_X,DROP_Y,CUBE_CM/2.0f};
  stage=Stage::PICK_APPROACH;
  Serial.println(F("SUPERVISED TRANSFER STARTED; NO AUTOMATIC JOINT MOVEMENT."));
  Serial.println(F("Cube: 2.54 cm. Entered Z is the CUBE CENTER height."));
  Serial.println(F("Drop: GRID (5,5), cube-center Z=1.27 cm. No stack tracking."));
  Serial.println(F("WARNING: IK has cm-scale errors; NEVER trust model alone."));
  Serial.println(F("Check every path and measure actual jaw center."));
  stagePrompt();
}

void advanceBlockTransfer() {
  if (stage == Stage::INACTIVE) {Serial.println(F("No transfer. B x y z")); return;}
  if (!initialized || armState != ArmState::IDLE) {
    Serial.println(F("U rejected: robot not initialized/IDLE.")); return;
  }
  switch(stage) {
    case Stage::PICK_APPROACH: stage=Stage::PICK_CENTER; break;
    case Stage::PICK_CENTER:
      Serial.println(F("Confirmed physical alignment. Closing jaws now."));
      closeGripper();
      stage=Stage::PICK_GRIPPED; break;
    case Stage::PICK_GRIPPED: stage=Stage::PICK_LIFTED; break;
    case Stage::PICK_LIFTED: stage=Stage::DROP_APPROACH; break;
    case Stage::DROP_APPROACH: stage=Stage::DROP_CENTER; break;
    case Stage::DROP_CENTER:
      Serial.println(F("Opening jaws now."));
      openGripper();
      stage=Stage::RELEASED; break;
    case Stage::RELEASED:
      Serial.println(F("Transfer finished; verify cube is clear and stable."));
      stage=Stage::INACTIVE; break;
    default: break;
  }
  stagePrompt();
}

void cancelBlockTransfer() {
  stage=Stage::INACTIVE;
  Serial.println(F("Transfer workflow canceled. No servo action performed."));
  Serial.println(F("If holding a cube, secure it manually before other movements."));
}
void printBlockTransferStatus() { stagePrompt(); }
