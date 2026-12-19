#ifndef LAKROBO6_HOMING_CONTROLLER_H
#define LAKROBO6_HOMING_CONTROLLER_H

#include <Arduino.h>

void homingInit();
void homingStart(float speedFeedPct, Print &out);
void homingCancel();
void homingUpdate(Print &out);
bool homingIsActive();

#endif // LAKROBO6_HOMING_CONTROLLER_H
