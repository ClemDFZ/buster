#pragma once

#include <stdint.h>

namespace telemetry {

void arm();
void setTelPeriodMs(uint16_t periodMs);
void setBinPeriodMs(uint16_t periodMs);
uint16_t telPeriodMs();
uint16_t binPeriodMs();
void emit();

}  // namespace telemetry
