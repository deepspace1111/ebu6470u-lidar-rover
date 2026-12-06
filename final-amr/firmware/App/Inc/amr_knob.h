#ifndef AMR_KNOB_H
#define AMR_KNOB_H

#include <stdbool.h>
#include <stdint.h>

void amr_knob_init(void);
void amr_knob_step(uint32_t now);

bool amr_knob_enabled(void);
void amr_knob_set_enabled(bool on);

float amr_knob_scale(void);
uint16_t amr_knob_raw(void);
uint16_t amr_knob_permille(void);
uint32_t amr_knob_samples(void);
uint32_t amr_knob_errors(void);

#endif
