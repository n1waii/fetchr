#ifndef PS2_H
#define PS2_H

#include <stdint.h>

void ps2_init(void);
void ps2_poll(void);

/* Claw wires. Safe while ps2_poll is not running. 1 drives the pin high. */
void ps2_claw_open(uint8_t on);
void ps2_claw_close(uint8_t on);
void ps2_claw_release(uint8_t on);

#endif
