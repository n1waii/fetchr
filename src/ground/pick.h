#ifndef PICK_H
#define PICK_H

#include "motor.h"

#include <stdint.h>

void pick_set_claw(uint8_t sig);
void pick_set_block(uint8_t sig);
void pick_set_bin(uint8_t sig);
uint8_t pick_claw(void);
void pick_set_gain(float gxx, float gxy, float gyx, float gyy);
void pick_set_tol(float px);
void pick_set_down(float mm);
void pick_set_lift(float mm);
void pick_set_drop(float dx_mm, float dy_mm);
void pick_set_off(float x_in, float y_in);
void pick_set_clear(float mm);
void pick_set_hold(uint32_t open_ms, uint32_t close_ms);

void pick_step(float du, float dv, motor_abort_fn abort_fn);
void pick_run(motor_abort_fn abort_fn);
void pick_pulse(uint8_t which, motor_abort_fn abort_fn);

#endif
