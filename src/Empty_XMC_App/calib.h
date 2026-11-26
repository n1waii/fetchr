#ifndef CALIB_H
#define CALIB_H

#include <stdint.h>

void calib_init(void);

void calib_set_load(uint32_t grams);
uint32_t calib_get_load(void);

uint8_t calib_set_scale(float mm_per_pulse);
float calib_get_mm_per_pulse(void);

void calib_note_pulses(uint32_t pulses);
uint32_t calib_last_pulses(void);

uint8_t calib_from_travel(float start_mm, float end_mm);
void calib_print(void);

#endif
