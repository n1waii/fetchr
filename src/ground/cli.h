#ifndef CLI_H
#define CLI_H

#include <stdint.h>

void cli_init(void);
void cli_poll(void);
void cli_print_help(void);
void cli_print_status(void);

/* 1 when the USB CLI sees s, S, or Ctrl-C. */
uint8_t cli_abort_poll(void);

#endif
