#include "Robot.h"

#include "Console.h"
#include "Display.h"
#include "Car.h"
#include "Imu.h"
#include "RcLink.h"
#include "Telemetry.h"
#include "config.h"

#include <Wire.h>

static void refreshLcd(bool force) {
  display::update(force, rc::remote(), rc::armed(), car.cmdX(), car.cmdY(), car.cmdYaw());
}

static const unsigned long kImuReloadAfterMs = 2000;
static const unsigned long kImuReloadEveryMs = 15000;

// Only while no motion is commanded: the reload blocks the control loop.
static void recoverImu(unsigned long now) {
  static unsigned long lastTryMs = 0;
  if (imu::faultAgeMs() < kImuReloadAfterMs || now - lastTryMs < kImuReloadEveryMs) {
    return;
  }
  if (car.cmdX() != 0.0f || car.cmdY() != 0.0f || car.cmdYaw() != 0.0f) {
    return;
  }
  lastTryMs = now;
  car.zeroMotion();
  imu::reload();
  car.armClock(micros());
}

namespace robot {

void begin() {
  Wire.begin();
  display::begin();

  car.attachEncoders();
  car.stopHardware();

  Serial.begin(cfg::kSerialBaud);
  delay(200);
  display::setState(STATE_SERIAL_OK);
  display::markSerialOk(millis());
  car.setLastCommandMs(millis());
  car.armClock(micros());
  telemetry::arm();

  rc::begin();
  console::printBanner();

  display::showCalibratingImu();
  imu::begin();
  display::showImuRunningLabel();
  refreshLcd(true);
}

void update() {
  rc::update();
  console::poll();
  imu::poll();

  const unsigned long now = millis();
  recoverImu(now);
  refreshLcd(false);
  if (display::promoteIfElapsed(now)) {
    refreshLcd(true);
  }
  if (car.applyCommandTimeout(now, rc::remote())) {
    Serial.println(F("> timeout stop"));
    refreshLcd(true);
  }

  if (!car.takeSample(micros())) {
    telemetry::emit();
    return;
  }
  car.controlStep();
  telemetry::emit();
}

}  // namespace robot
