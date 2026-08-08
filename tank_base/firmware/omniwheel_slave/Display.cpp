#include "Display.h"

#include "config.h"

#include <LiquidCrystal_I2C.h>
#include <stdio.h>

static LiquidCrystal_I2C lcd(cfg::kLcdAddr, cfg::kLcdCols, cfg::kLcdRows);
static RobotState g_state = STATE_BOOTING;
static unsigned long g_serialOkSinceMs = 0;
static unsigned long g_lastLcdUpdateMs = 0;

static const char* robotStateStr(uint8_t s) {
  if (s == (uint8_t)STATE_BOOTING) {
    return "Booting";
  }
  if (s == (uint8_t)STATE_SERIAL_OK) {
    return "Serial ok";
  }
  return "Running";
}

static void writeLcdLinePadded(uint8_t row, const char* text) {
  lcd.setCursor(0, row);
  char out[cfg::kLcdCols + 1];
  snprintf(out, sizeof(out), "%-16s", text);
  lcd.print(out);
}

namespace display {

void begin() {
  lcd.init();
  lcd.backlight();
  update(true, false, false, 0.0f, 0.0f, 0.0f);
}

void setState(RobotState state) { g_state = state; }

void markSerialOk(unsigned long now) { g_serialOkSinceMs = now; }

bool promoteIfElapsed(unsigned long now) {
  if (g_state == STATE_SERIAL_OK && (now - g_serialOkSinceMs) > cfg::kSerialOkDisplayMs) {
    g_state = STATE_RUNNING;
    return true;
  }
  return false;
}

void showCalibratingImu() {
  lcd.clear();
  lcd.setCursor(2, 0);
  lcd.print(F("Calibrating"));
  lcd.setCursor(5, 1);
  lcd.print(F("IMU"));
}

void showImuRunningLabel() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Running"));
}

void update(bool force, bool rcRemote, bool rcArmed, float x, float y, float yaw) {
  const unsigned long now = millis();
  if (!force && (now - g_lastLcdUpdateMs) < cfg::kLcdUpdatePeriodMs) {
    return;
  }
  g_lastLcdUpdateMs = now;
  const char* line0 = robotStateStr((uint8_t)g_state);
  if (g_state == STATE_RUNNING) {
    if (rcRemote && rcArmed) {
      line0 = "RC";
    } else if (rcRemote) {
      line0 = "RC safe";
    } else {
      line0 = "Slave";
    }
  }
  writeLcdLinePadded(0, line0);
  char sx[6];
  char sy[6];
  char sz[6];
  dtostrf(x, 4, 1, sx);
  dtostrf(y, 4, 1, sy);
  dtostrf(yaw, 4, 1, sz);
  char line2[cfg::kLcdCols + 1];
  snprintf(line2, sizeof(line2), "X%sY%sZ%s", sx, sy, sz);
  writeLcdLinePadded(1, line2);
}

}  // namespace display
