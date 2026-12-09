#ifndef PIXY_H
#define PIXY_H

#include <stdint.h>

#define PIXY_SIG_COUNT 7U

typedef struct {
    uint8_t seen;
    uint8_t x;
    uint8_t y;
    uint8_t w;
    uint8_t h;
} pixy_blob_t;

void pixy_init(void);
uint32_t pixy_ms(void);

/* 1 = the Pixy answered. seen may still be 0. */
uint8_t pixy_read(uint8_t sig, pixy_blob_t *blob);
/* 1 when (x, y) is inside the four calibration corners, or on an edge. */
uint8_t pixy_inside(float x, float y);
uint8_t pixy_calibrated(void);
void pixy_pixel_to_floor(float u, float v, float *x_in, float *y_in);

/* Blocking 4-corner capture on the USB CLI. */
void pixy_calibrate(void);

#endif
