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
/* One cable step that was not an xyz move. Positive reel_mm winds in.
 * Tracked z moves so the zero command stays the low spot. */
void motion_note_reel(motor_id_t id, float reel_mm);

uint8_t motion_set_frame(float width_mm, float depth_mm, float high_mm);
uint8_t motion_set_corner(motor_id_t id, int8_t sign_x, int8_t sign_y);

/* Signed cable millimeters. Positive reels that cable in.
 * x and y stay put. z follows the cable so a later drop can find zero. */
motion_result_t motion_cables(const float mm[MOTOR_COUNT], motor_abort_fn abort_fn);

/* Same cable move, no per-motor dump. Level XY is the bench pair:
 * X-pulley then A-pulley, as two commands. +z on motion_level_z reels
 * all four cables in. x and y stay put. z follows the cable. */
motion_result_t motion_level_xy(float dx_mm, float dy_mm, motor_abort_fn abort_fn);
motion_result_t motion_level_z(float up_mm, motor_abort_fn abort_fn);

/* Carrier move in millimeters. +x and +y are across the frame, +z is up.
 * All four cables move together. */
motion_result_t motion_xyz(float dx_mm, float dy_mm, float dz_mm, motor_abort_fn abort_fn);

/* Raise one edge without touching the other tilt. Positive mm raises the
 * + side of that axis. Each of the four cables moves by half of mm. */
motion_result_t motion_tilt(char axis, float mm, motor_abort_fn abort_fn);

/* Turn the plate in the horizontal plane. Positive and negative turn
 * opposite ways. Uses the two diagonals, not one motor. */
motion_result_t motion_twist(float mm, motor_abort_fn abort_fn);

const char *motion_result_text(motion_result_t result);

#endif
