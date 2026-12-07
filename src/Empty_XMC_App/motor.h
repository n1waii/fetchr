#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

typedef enum {
    MOTOR_X = 0,
    MOTOR_Y = 1,
    MOTOR_Z = 2,
    MOTOR_A = 3,
    MOTOR_COUNT = 4
} motor_id_t;

typedef uint8_t (*motor_abort_fn)(void);

void motor_init(void);

void motor_set_enabled(motor_id_t id, uint8_t enable);
uint8_t motor_is_enabled(motor_id_t id);

void motor_set_dir(motor_id_t id, uint8_t level);
void motor_toggle_dir(motor_id_t id);
uint8_t motor_get_dir(motor_id_t id);

uint8_t motor_set_microstep(motor_id_t id, uint32_t micro);
uint32_t motor_get_microstep(motor_id_t id);

uint8_t motor_set_pulse_us(motor_id_t id, uint32_t us);
uint32_t motor_get_pulse_high_us(motor_id_t id);
uint32_t motor_get_pulse_low_us(motor_id_t id);

uint32_t motor_emitted(motor_id_t id);
uint8_t motor_was_aborted(motor_id_t id);

uint32_t motor_move_pulses(motor_id_t id, uint32_t count, motor_abort_fn abort_fn);
uint32_t motor_turn_revs(motor_id_t id, uint32_t revs, motor_abort_fn abort_fn);
uint32_t motor_move_mm(motor_id_t id, float mm, motor_abort_fn abort_fn);

/* Signed counts: positive reels that cable in (winds tighter, goes up).
 * Motors with a non-zero count step in the same interval.
 * Returns 0 if any count is out of range. */
uint8_t motor_move_together(const int32_t counts[MOTOR_COUNT],
                            int32_t done[MOTOR_COUNT],
                            uint8_t *aborted,
                            motor_abort_fn abort_fn);

void motor_set_reel_dir(motor_id_t id, uint8_t level);
uint8_t motor_get_reel_dir(motor_id_t id);

void motor_step_once(motor_id_t id, uint32_t period_us);

const char *motor_name(motor_id_t id);

#endif
