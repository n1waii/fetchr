#ifndef CAM_LINK_H
#define CAM_LINK_H

#include <stdint.h>

#define CAM_SIG_COUNT 7U

typedef struct {
    uint8_t seen;
    uint8_t x;
    uint8_t y;
    int16_t x10;
    int16_t y10;
} cam_blob_t;

void cam_link_init(void);
void cam_link_poll(void);
uint8_t cam_link_valid(void);
uint32_t cam_link_age_ms(void);
uint32_t cam_link_lines(void);
const cam_blob_t *cam_link_blob(uint8_t sig);
void cam_link_print(void);

#endif
