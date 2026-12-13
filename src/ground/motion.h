#ifndef MOTION_H
#define MOTION_H

#include "motor.h"

#include <stdint.h>

typedef enum {
    MOTION_OK = 0,
    MOTION_NO_SCALE,
    MOTION_TOO_FAR,
    MOTION_OUTSIDE,
    MOTION_BAD_CORNER,
    MOTION_TOO_SMALL,
    MOTION_BAD_FRAME,
    MOTION_ABORTED
} motion_result_t;

void motion_init(void);
void motion_print(void);
void motion_print_pos(void);
void motion_zero(void);
float motion_z(void);
void motion_note_reel(motor_id_t id, float reel_mm);

uint8_t motion_set_frame(float width_mm, float depth_mm, float high_mm);
uint8_t motion_set_corner(motor_id_t id, int8_t sign_x, int8_t sign_y);

motion_result_t motion_cables(const float mm[MOTOR_COUNT], motor_abort_fn abort_fn);
motion_result_t motion_level_xy(float dx_mm, float dy_mm, motor_abort_fn abort_fn);
motion_result_t motion_level_z(float up_mm, motor_abort_fn abort_fn);

motion_result_t motion_xyz(float dx_mm, float dy_mm, float dz_mm, motor_abort_fn abort_fn);
motion_result_t motion_tilt(char axis, float mm, motor_abort_fn abort_fn);
motion_result_t motion_twist(float mm, motor_abort_fn abort_fn);

const char *motion_result_text(motion_result_t result);

#endif
