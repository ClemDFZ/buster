#include "RcLink.h"

#include "Car.h"
#include "config.h"

#include <CrsfSerial.h>

// CRSF (Serial1, 420000). Défaut: slave (VEL USB). Remote seulement si LQ>0 et CH6 haut.
// Sticks: même mix que mega_ctrl (pitch→vx, roll→vy, yaw→omega), puis PI existant.
static CrsfSerial g_crsf(Serial1, CRSF_BAUDRATE);
static bool g_rcLink = false;
static bool g_rcRemote = false;
static bool g_rcArmed = false;
static float g_rcScale = 1.0f;
static uint8_t g_rcLq = 0;
static unsigned long g_rcStatsMs = 0;
static bool g_rcChannels = false;
static int g_us[16];
static unsigned long g_rcStreamMs = 0;

static bool rcSwitchOn(int us) { return us >= 1500; }

/** ±8 % autour du neutre de chaque axe : consigne nulle, donc PWM 0. */
static float rcStick(int v) {
  if (v > -8 && v < 8) {
    return 0.0f;
  }
  return Car::clampUnit((float)v / 100.0f);
}

/** Trames canaux fraîches. Ce RX n'envoie pas de Link Statistics, LQ reste à 0. */
static bool rcHasRadio() {
  return g_crsf.isLinkUp() && g_rcChannels;
}

static void rcOnLinkStats(crsfLinkStatistics_t* ls) {
  if (ls == nullptr) {
    return;
  }
  g_rcLq = ls->uplink_Link_quality;
  g_rcStatsMs = millis();
}

/** Quitte le remote sans toucher une consigne USB déjà en cours. */
static void rcLeaveRemote() {
  g_rcLink = false;
  if (!g_rcRemote) {
    g_rcArmed = false;
    return;
  }
  g_rcRemote = false;
  g_rcArmed = false;
  car.zeroMotion();
  car.markCommandStale(millis());
  Serial.println(F("> rc slave"));
}

static void rcOnLinkDown() {
  g_rcLq = 0;
  rcLeaveRemote();
}

static void rcStream(unsigned long now) {
  if (now - g_rcStreamMs < 50UL) {
    return;
  }
  g_rcStreamMs = now;
  Serial.print(F("RC,"));
  Serial.print(now);
  Serial.print(',');
  Serial.print(g_rcLq);
  for (uint8_t i = 0; i < 16; i++) {
    Serial.print(',');
    Serial.print(g_us[i]);
  }
  Serial.write('\n');
  Serial.write((uint8_t)0);
}

static void rcOnChannels() {
  for (uint8_t i = 0; i < 16; i++) {
    g_us[i] = g_crsf.getChannel(i + 1);
  }
  g_rcChannels = true;
  if (!rcHasRadio()) {
    rcLeaveRemote();
    return;
  }
  g_rcLink = true;

  const int pitch = constrain(map(g_crsf.getChannel(3), 1000, 2000, -100, 100), -100, 100);
  const int roll = -constrain(map(g_crsf.getChannel(2), 1000, 2000, -100, 100), -100, 100);
  const int yaw = -constrain(map(g_crsf.getChannel(4), 1000, 2000, -100, 100), -100, 100);
  const int ch9 = g_crsf.getChannel(9);
  float scale = 1.0f;
  if (ch9 >= 800 && ch9 <= 2200) {
    const int lp = constrain(ch9, 1000, 2000);
    scale = (float)(lp - 1000) / 1000.0f;
  }
  g_rcScale = scale;
  const bool armed = rcSwitchOn(g_crsf.getChannel(5));
  const bool remote = rcSwitchOn(g_crsf.getChannel(6));

  if (remote != g_rcRemote) {
    g_rcRemote = remote;
    g_rcArmed = armed;
    car.zeroMotion();
    car.stampCommand(millis());
    Serial.println(remote ? F("> rc remote") : F("> rc slave"));
    if (!remote) {
      return;
    }
  }
  g_rcArmed = armed;
  if (!g_rcRemote) {
    return;
  }

  car.stampCommand(millis());
  if (!g_rcArmed) {
    if (car.cmdX() != 0.0f || car.cmdY() != 0.0f || car.cmdYaw() != 0.0f) {
      car.zeroMotion();
    }
    return;
  }

  car.set_car_setpoints(rcStick(pitch) * g_rcScale, rcStick(roll) * g_rcScale, rcStick(yaw) * g_rcScale);
  car.nudgeOuterLoop();
}

namespace rc {

void begin() {
  g_crsf.onPacketChannels = &rcOnChannels;
  g_crsf.onPacketLinkStatistics = &rcOnLinkStats;
  g_crsf.onLinkDown = &rcOnLinkDown;
  g_crsf.begin();
}

void update() {
  g_crsf.loop();
  if (g_rcRemote && !rcHasRadio()) {
    rcLeaveRemote();
  }
  rcStream(millis());
}

bool remote() { return g_rcRemote; }
bool armed() { return g_rcArmed; }
bool linkUp() { return g_rcLink; }
uint8_t lq() { return g_rcLq; }
float scale() { return g_rcScale; }
}  // namespace rc
