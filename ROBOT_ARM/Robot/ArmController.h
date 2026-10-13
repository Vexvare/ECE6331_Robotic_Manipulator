#pragma once
#include "MotionPlanner.h"
#include "Display.h"

// Current commanded positions (not measured encoder positions).
struct ObjectPose
{
    Pose pickup;
    Pose drop;
    bool hasPickup;
    bool hasDrop;
};

enum class ArmState : uint8_t
{
    UNINITIALIZED, IDLE, PICKUP_PREVIEW, GRIP_TEST, HOLDING_OBJECT, AT_DROP
};

constexpr uint8_t MAX_OBJECTS = 10;
extern ArmState armState;
extern ObjectPose objects[MAX_OBJECTS];
extern int activeObject;
extern int currentUs[JOINT_COUNT];
extern int gripperUs;
extern bool initialized;

void openGripper();
void closeGripper();
void initializeArm();
void previewPickup(int id);
bool runAutomaticStackingSequence();
const char *getArmStateText();
DisplayStatus getDisplayStatus();
void updateDisplay(bool force = false);
