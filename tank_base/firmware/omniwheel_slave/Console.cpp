#include "Console.h"

#include "Car.h"
#include "Imu.h"
#include "RcLink.h"
#include "Telemetry.h"
#include "config.h"

#include <stdlib.h>
#include <string.h>

static char g_lineBuf[cfg::kLineBufCap];
static uint8_t g_lineLen = 0;
static bool g_debugMode = false;

static bool streqi(const char* a, const char* b) {
  while (*a != '\0' && *b != '\0') {
    char ca = *a;
    char cb = *b;
    if (ca >= 'A' && ca <= 'Z') {
      ca = (char)(ca - 'A' + 'a');
    }
    if (cb >= 'A' && cb <= 'Z') {
      cb = (char)(cb - 'A' + 'a');
    }
    if (ca != cb) {
      return false;
    }
    a++;
    b++;
  }
  return *a == *b;
}

static int motorIndexFromName(const char* name) {
  if (!strncmp(name, "FL", 2)) {
    return 0;
  }
  if (!strncmp(name, "FR", 2)) {
    return 1;
  }
  if (!strncmp(name, "RL", 2)) {
    return 2;
  }
  if (!strncmp(name, "RR", 2)) {
    return 3;
  }
  return -1;
}

static bool parseVelCommand(const char* line, float* x, float* y, float* yaw) {
  if (strncmp(line, "VEL:", 4) != 0) {
    return false;
  }
  const char* payload = line + 4;
  const char* c1 = strchr(payload, ',');
  if (c1 == nullptr) {
    return false;
  }
  const char* c2 = strchr(c1 + 1, ',');
  if (c2 == nullptr) {
    return false;
  }
  if (strchr(c2 + 1, ',') != nullptr) {
    return false;
  }
  char sx[24];
  char sy[24];
  char syaw[24];
  const size_t lx = (size_t)(c1 - payload);
  const size_t ly = (size_t)(c2 - (c1 + 1));
  const size_t lyaw = strlen(c2 + 1);
  if (lx == 0 || ly == 0 || lyaw == 0 || lx >= sizeof(sx) || ly >= sizeof(sy) || lyaw >= sizeof(syaw)) {
    return false;
  }
  memcpy(sx, payload, lx);
  sx[lx] = '\0';
  memcpy(sy, c1 + 1, ly);
  sy[ly] = '\0';
  memcpy(syaw, c2 + 1, lyaw);
  syaw[lyaw] = '\0';
  *x = (float)atof(sx);
  *y = (float)atof(sy);
  *yaw = (float)atof(syaw);
  return true;
}

static void printStatus() {
  Serial.print(F("> status x="));
  Serial.print(car.cmdX(), 3);
  Serial.print(F(" y="));
  Serial.print(car.cmdY(), 3);
  Serial.print(F(" yaw="));
  Serial.print(car.cmdYaw(), 3);
  Serial.print(F(" imu="));
  Serial.print(imu::ok() ? "ok" : "no");
  Serial.print(F(" yawsrc="));
  Serial.print(car.yawSource() == YAW_IMU ? "IMU" : "ODO");
  Serial.print(F(" R="));
  Serial.print(car.wheelRadiusM(), 3);
  Serial.print(F(" L="));
  Serial.print(car.halfBM(), 3);
  Serial.print(F(" vmax="));
  Serial.print(car.vMaxMps(), 2);
  Serial.print(F(" wmax="));
  Serial.print(car.yawRateMax(), 2);
  Serial.print(F(" rc="));
  Serial.print(rc::remote() ? "remote" : "slave");
  Serial.print(rc::armed() ? " arm=1" : " arm=0");
  Serial.print(rc::linkUp() ? " link=1" : " link=0");
  Serial.print(F(" lq="));
  Serial.print(rc::lq());
  Serial.print(F(" scale="));
  Serial.print(rc::scale(), 2);
  Serial.print(F(" PI_vx kp,ki,imax="));
  Serial.print(car.piVx().kp, 4);
  Serial.print(",");
  Serial.print(car.piVx().ki, 4);
  Serial.print(",");
  Serial.print(car.piVx().imax, 2);
  Serial.print(F(" age_ms="));
  Serial.println((unsigned long)(millis() - car.lastCommandMs()));
}

static void reject(const char* line) {
  Serial.print(F("> err "));
  Serial.println(line);
}

static void onStop(const char* line) {
  (void)line;
  if (rc::remote()) {
    return;
  }
  car.zeroMotion();
  car.stampCommand(millis());
  Serial.println(F("> ok stop"));
}

static void onStatus(const char* line) {
  (void)line;
  printStatus();
}

static void onDebugOn(const char* line) {
  (void)line;
  g_debugMode = true;
  Serial.println(F("> ok debug on"));
}

static void onDebugOff(const char* line) {
  (void)line;
  g_debugMode = false;
  Serial.println(F("> ok debug off"));
}

static void onTel(const char* line) {
  int v = atoi(line + 4);
  telemetry::setTelPeriodMs((v < 0) ? 0 : (uint16_t)constrain(v, 0, 2000));
  Serial.print(F("> ok tel "));
  Serial.println(telemetry::telPeriodMs());
}

static void onBin(const char* line) {
  int v = atoi(line + 4);
  telemetry::setBinPeriodMs((v < 0) ? 0 : (uint16_t)constrain(v, 0, 2000));
  Serial.print(F("> ok bin "));
  Serial.println(telemetry::binPeriodMs());
}

static void onLimits(const char* line) {
  const char* p = line + 7;
  const char* c1 = strchr(p, ',');
  if (!c1) {
    Serial.println(F("ERR:LIMITS"));
    return;
  }
  char b1[20], b2[20];
  size_t n1 = (size_t)(c1 - p);
  if (n1 >= sizeof(b1)) {
    Serial.println(F("ERR:LIMITS"));
    return;
  }
  memcpy(b1, p, n1);
  b1[n1] = '\0';
  strncpy(b2, c1 + 1, sizeof(b2) - 1);
  b2[sizeof(b2) - 1] = '\0';
  car.setLimits((float)atof(b1), (float)atof(b2));
  Serial.print(F("> ok limits vmax="));
  Serial.print(car.vMaxMps(), 3);
  Serial.print(F(" yawmax="));
  Serial.println(car.yawRateMax(), 3);
}

static void onGeom(const char* line) {
  const char* p = line + 5;
  const char* c1 = strchr(p, ',');
  if (!c1) {
    Serial.println(F("ERR:GEOM"));
    return;
  }
  char b1[20], b2[20];
  size_t n1 = (size_t)(c1 - p);
  if (n1 >= sizeof(b1)) {
    Serial.println(F("ERR:GEOM"));
    return;
  }
  memcpy(b1, p, n1);
  b1[n1] = '\0';
  strncpy(b2, c1 + 1, sizeof(b2) - 1);
  b2[sizeof(b2) - 1] = '\0';
  car.setGeometry((float)atof(b1), (float)atof(b2));
  Serial.print(F("> ok geom R="));
  Serial.print(car.wheelRadiusM(), 4);
  Serial.print(F(" L="));
  Serial.println(car.halfBM(), 4);
}

static void onYawSrc(const char* line) {
  const char* p = line + 8;
  if (streqi(p, "imu") || !strcmp(p, "1")) {
    car.setYawSource(YAW_IMU);
    Serial.println(F("> ok yawsrc IMU"));
  } else if (streqi(p, "odo") || !strcmp(p, "0")) {
    car.setYawSource(YAW_ODO);
    Serial.println(F("> ok yawsrc ODO"));
  } else {
    Serial.println(F("ERR:YAW_SRC"));
  }
}

static void onPi(const char* line) {
  const char* p = line + 3;
  const char* c0 = strchr(p, ',');
  if (!c0) {
    Serial.println(F("ERR:PI"));
    return;
  }
  char axis[8];
  size_t na = (size_t)(c0 - p);
  if (na >= sizeof(axis)) {
    Serial.println(F("ERR:PI"));
    return;
  }
  memcpy(axis, p, na);
  axis[na] = '\0';
  const char* c1 = strchr(c0 + 1, ',');
  const char* c2 = c1 ? strchr(c1 + 1, ',') : nullptr;
  if (!c1 || !c2) {
    Serial.println(F("ERR:PI"));
    return;
  }
  char b1[20], b2[20], b3[20];
  size_t n1 = (size_t)(c1 - (c0 + 1));
  size_t n2 = (size_t)(c2 - (c1 + 1));
  if (n1 >= sizeof(b1) || n2 >= sizeof(b2)) {
    Serial.println(F("ERR:PI"));
    return;
  }
  memcpy(b1, c0 + 1, n1);
  b1[n1] = '\0';
  memcpy(b2, c1 + 1, n2);
  b2[n2] = '\0';
  strncpy(b3, c2 + 1, sizeof(b3) - 1);
  b3[sizeof(b3) - 1] = '\0';
  float kp = (float)atof(b1);
  float ki = (float)atof(b2);
  float imax = (float)atof(b3);
  uint8_t axisId = 0;
  if (streqi(axis, "vx")) {
    axisId = 0;
  } else if (streqi(axis, "vy")) {
    axisId = 1;
  } else if (streqi(axis, "yaw")) {
    axisId = 2;
  } else {
    Serial.println(F("ERR:PI axis"));
    return;
  }
  car.setPi(axisId, kp, ki, imax);
  Serial.print(F("> ok pi "));
  Serial.print(axis);
  Serial.print(' ');
  Serial.print(kp, 4);
  Serial.print(' ');
  Serial.print(ki, 4);
  Serial.print(' ');
  Serial.println(imax, 4);
}

static void onMotPid(const char* line) {
  const char* p = line + 7;
  const char* c0 = strchr(p, ',');
  if (!c0) {
    Serial.println(F("ERR:MOTPID"));
    return;
  }
  char name[8];
  size_t nn = (size_t)(c0 - p);
  if (nn >= sizeof(name)) {
    Serial.println(F("ERR:MOTPID"));
    return;
  }
  memcpy(name, p, nn);
  name[nn] = '\0';
  int idx = motorIndexFromName(name);
  if (idx < 0) {
    Serial.println(F("ERR:MOTPID name"));
    return;
  }
  const char* c1 = strchr(c0 + 1, ',');
  const char* c2 = c1 ? strchr(c1 + 1, ',') : nullptr;
  if (!c1 || !c2) {
    Serial.println(F("ERR:MOTPID"));
    return;
  }
  char b1[20], b2[20], b3[20];
  size_t n1 = (size_t)(c1 - (c0 + 1));
  size_t n2 = (size_t)(c2 - (c1 + 1));
  if (n1 >= sizeof(b1) || n2 >= sizeof(b2)) {
    Serial.println(F("ERR:MOTPID"));
    return;
  }
  memcpy(b1, c0 + 1, n1);
  b1[n1] = '\0';
  memcpy(b2, c1 + 1, n2);
  b2[n2] = '\0';
  strncpy(b3, c2 + 1, sizeof(b3) - 1);
  b3[sizeof(b3) - 1] = '\0';
  car.setMotorGains(idx, (float)atof(b1), (float)atof(b2), (float)atof(b3));
  Serial.print(F("> ok motpid "));
  Serial.print(name);
  Serial.print(' ');
  Serial.print(b1);
  Serial.print(' ');
  Serial.print(b2);
  Serial.print(' ');
  Serial.println(b3);
}

static void onVel(const char* line) {
  float x = 0.0f;
  float y = 0.0f;
  float yaw = 0.0f;
  if (!parseVelCommand(line, &x, &y, &yaw)) {
    reject(line);
    return;
  }
  if (rc::remote()) {
    return;
  }
  car.set_car_setpoints(-Car::clampUnit(x), Car::clampUnit(y), Car::clampUnit(yaw));
  car.nudgeOuterLoop();
  if (g_debugMode) {
    Serial.print(F("> dbg vel rx="));
    Serial.print(x, 3);
    Serial.print(F(" ry="));
    Serial.print(y, 3);
    Serial.print(F(" ryaw="));
    Serial.print(yaw, 3);
    Serial.print(F(" | cx="));
    Serial.print(car.cmdX(), 3);
    Serial.print(F(" cy="));
    Serial.print(car.cmdY(), 3);
    Serial.print(F(" cyaw="));
    Serial.println(car.cmdYaw(), 3);
  }
  car.stampCommand(millis());
}

struct Cmd {
  const char* key;
  uint8_t len;
  bool prefix;
  void (*fn)(const char* line);
};

static const Cmd kCmds[] = {
    {"STOP", 4, false, onStop},
    {"STATUS", 6, false, onStatus},
    {"DEBUG:ON", 8, false, onDebugOn},
    {"DEBUG:1", 7, false, onDebugOn},
    {"DEBUG:OFF", 9, false, onDebugOff},
    {"DEBUG:0", 7, false, onDebugOff},
    {"TEL:", 4, true, onTel},
    {"BIN:", 4, true, onBin},
    {"LIMITS:", 7, true, onLimits},
    {"GEOM:", 5, true, onGeom},
    {"YAW_SRC:", 8, true, onYawSrc},
    {"PI:", 3, true, onPi},
    {"MOTPID:", 7, true, onMotPid},
    {"VEL:", 4, true, onVel},
};

static void parseLine(const char* line) {
  for (uint8_t i = 0; i < sizeof(kCmds) / sizeof(kCmds[0]); i++) {
    const Cmd& cmd = kCmds[i];
    if (cmd.prefix) {
      if (strncmp(line, cmd.key, cmd.len) == 0) {
        cmd.fn(line);
        return;
      }
    } else if (strcmp(line, cmd.key) == 0) {
      cmd.fn(line);
      return;
    }
  }
  reject(line);
}

namespace console {

void printBanner() {
  Serial.println(F("> OMNIWHEEL_SLAVE_READY"));
  Serial.println(
      F("> VEL:x,y,yaw | STOP | STATUS | DEBUG:ON/OFF | TEL:ms | BIN:ms | LIMITS:vmax_m_s,yawrate_rad_s | GEOM:R_m,L_m"));
  Serial.println(F("> PI:VX|VY|YAW,kp,ki,imax | YAW_SRC:IMU|ODO | MOTPID:FL|FR|RL|RR,kp,ki,kd"));
  Serial.println(F("> BIN:ms DriveFrame v3 COBS (default 20); TEL:ms ASCII OMNI (default 0)"));
  Serial.println(F("> CRSF default slave; remote if LQ>0 and CH6 high (CH5 arm, CH9 scale)"));
  Serial.println(F("> IMU: same CalibrateMPU+load_DMP as rc_control; INT pin -> dmp_read_fifo() in loop"));
}

void poll() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (g_lineLen > 0) {
        g_lineBuf[g_lineLen] = '\0';
        parseLine(g_lineBuf);
        g_lineLen = 0;
      }
      continue;
    }
    if (g_lineLen < sizeof(g_lineBuf) - 1) {
      g_lineBuf[g_lineLen++] = c;
    } else {
      g_lineLen = 0;
      Serial.println(F("> err line too long"));
    }
  }
}

}  // namespace console
