/**
 * Banc RR uniquement. Même câblage que omniwheel_slave :
 *   RR_A = 7, RR_B = 9, encodeur A = 62, B = 63.
 * Les trois autres ponts sont forcés à 0.
 *
 * USB 115200, une ligne :
 *   RUN <pct>   pct entier -100..100  (signe = sens)
 *   STOP
 * Réponse : OK pwm=<duty  -255..255>
 * Toutes les 200 ms : STAT pwm=.. ticks=..
 */
#include <Arduino.h>

static const int kRrA = 7;
static const int kRrB = 9;
static const int kEncA = 62;
static const int kEncB = 63;

static const int kOtherA[] = {10, 46, 6};
static const int kOtherB[] = {11, 44, 5};

static const long kBaud = 115200L;
static const unsigned long kStatPeriodMs = 200UL;

static int gPwm = 0;
static volatile long gTicks = 0;
static uint8_t gLastEnc = 0;
static char gLine[32];
static uint8_t gLineLen = 0;

static const int8_t kQuad[16] = {
  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};

static void applyPwm(int pwm) {
  pwm = constrain(pwm, -255, 255);
  gPwm = pwm;
  if (pwm >= 0) {
    analogWrite(kRrA, pwm);
    analogWrite(kRrB, 0);
  } else {
    analogWrite(kRrA, 0);
    analogWrite(kRrB, -pwm);
  }
}

static void pollEncoder() {
  const uint8_t a = (uint8_t)digitalRead(kEncA);
  const uint8_t b = (uint8_t)digitalRead(kEncB);
  const uint8_t cur = (uint8_t)((a << 1) | b);
  const uint8_t tr = (uint8_t)((gLastEnc << 2) | cur);
  gTicks += kQuad[tr];
  gLastEnc = cur;
}

static void handleLine(char *line) {
  while (*line == ' ') {
    line++;
  }
  if (strncmp(line, "STOP", 4) == 0) {
    applyPwm(0);
    Serial.println(F("OK pwm=0"));
    return;
  }
  if (strncmp(line, "RUN", 3) == 0) {
    int pct = atoi(line + 3);
    pct = constrain(pct, -100, 100);
    const int pwm = (int)lround((double)pct * 255.0 / 100.0);
    applyPwm(pwm);
    Serial.print(F("OK pwm="));
    Serial.println(gPwm);
    return;
  }
  Serial.println(F("ERR"));
}

void setup() {
  pinMode(kRrA, OUTPUT);
  pinMode(kRrB, OUTPUT);
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(kOtherA[i], OUTPUT);
    pinMode(kOtherB[i], OUTPUT);
    analogWrite(kOtherA[i], 0);
    analogWrite(kOtherB[i], 0);
  }
  pinMode(kEncA, INPUT_PULLUP);
  pinMode(kEncB, INPUT_PULLUP);
  gLastEnc = (uint8_t)((digitalRead(kEncA) << 1) | digitalRead(kEncB));
  applyPwm(0);
  Serial.begin(kBaud);
  Serial.println(F("test_drv RR ready"));
}

void loop() {
  pollEncoder();

  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (gLineLen > 0) {
        gLine[gLineLen] = '\0';
        handleLine(gLine);
        gLineLen = 0;
      }
    } else if (gLineLen < sizeof(gLine) - 1) {
      gLine[gLineLen++] = c;
    }
  }

  static unsigned long lastStat = 0;
  const unsigned long now = millis();
  if (now - lastStat >= kStatPeriodMs) {
    lastStat = now;
    const long ticks = gTicks;
    Serial.print(F("STAT pwm="));
    Serial.print(gPwm);
    Serial.print(F(" ticks="));
    Serial.println(ticks);
  }
}
