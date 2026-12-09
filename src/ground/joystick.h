#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdint.h>

void joystick_init(void);
void joystick_poll(void);
void joystick_set_enabled(uint8_t enable);
uint8_t joystick_is_enabled(void);

#endif
