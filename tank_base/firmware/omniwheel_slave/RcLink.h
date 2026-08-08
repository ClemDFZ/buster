#pragma once

#include <stdint.h>

namespace rc {

void begin();
void update();

bool remote();
bool armed();
bool linkUp();
uint8_t lq();
float scale();

}  // namespace rc
