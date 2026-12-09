#ifndef CALIB_H
#define CALIB_H

#include "motor.h"

#include <stdint.h>

void calib_init(void);

void calib_set_load(uint32_t grams);
uint32_t calib_get_load(void);

uint8_t calib_set_scale(motor_id_t id, float mm_per_pulse);
float calib_get_mm_per_pulse(motor_id_t id);

void calib_note_pulses(motor_id_t id, uint32_t pulses);
uint32_t calib_last_pulses(motor_id_t id);

uint8_t calib_from_travel(motor_id_t id, float start_mm, float end_mm);
void calib_print(void);

#endif
