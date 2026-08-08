#pragma once

#include <Arduino.h>
#include <stdint.h>

enum RobotState : uint8_t { STATE_BOOTING = 0, STATE_SERIAL_OK = 1, STATE_RUNNING = 2 };

namespace display {

void begin();
void setState(RobotState state);
void markSerialOk(unsigned long now);
bool promoteIfElapsed(unsigned long now);
void showCalibratingImu();
void showImuRunningLabel();
void update(bool force, bool rcRemote, bool rcArmed, float x, float y, float yaw);

}  // namespace display
