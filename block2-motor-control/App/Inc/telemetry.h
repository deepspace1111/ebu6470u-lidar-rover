#ifndef TELEMETRY_H
#define TELEMETRY_H
#include <stdint.h>
void Telemetry_Init(void);
void Telemetry_Task(uint32_t now);
#endif
