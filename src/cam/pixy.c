#include "pixy.h"
#include "board.h"
#include "uart.h"
#include "fmt.h"
#include "soft_i2c.h"
#include "time.h"

#include <stdio.h>

#define PIXY_ADDR         0x01U
#define MIN_W             2U
#define MIN_H             2U
#define CAL_SAMPLES       15
#define CAM_HEIGHT_CM     99.06f
#define SQUARE_IN         20.0f
#define CAL_OBJ_HEIGHT_CM 10.5f
#define OBJ_HEIGHT_CM     10.5f
#define IMG_CX            128.0f
#define IMG_CY            100.0f

/* X (0,0), A (20,0), Z (20,20), Y (0,20). Pixels from the bench. */
#define CAL_SAVED 1
static const float CAL_PX[4] = {97.0f, 97.0f, 197.0f, 193.0f};
static const float CAL_PY[4] = {97.0f, 200.0f, 200.0f, 100.0f};

static const char *CORNER_NAMES[4] = {
    "corner 1 = X motor corner (0,0)",
    "corner 2 = A motor corner (20,0)",
    "corner 3 = Z motor corner (20,20)",
    "corner 4 = Y motor corner (0,20)"
};

static const soft_i2c_t pixy_bus = {
    .port = PIXY_SCL_PORT,
    .scl = PIXY_SCL_PIN,
    .sda = PIXY_SDA_PIN
};

static float cal_px[4];
static float cal_py[4];
static uint8_t cal_valid;
static double homog[9];
static float nadir_x = 10.0f;
static float nadir_y = 10.0f;

uint32_t pixy_ms(void)
{
    return time_ms();
}

static uint8_t pixy_query(uint8_t sig, uint8_t out[5])
{
    return soft_i2c_read_block(&pixy_bus, PIXY_ADDR, (uint8_t)(0x50U + sig), out, 5U);
}

uint8_t pixy_read(uint8_t sig, pixy_blob_t *blob)
{
    uint8_t raw[5];

    blob->seen = 0U;
    blob->x = 0U;
    blob->y = 0U;
    blob->w = 0U;
    blob->h = 0U;
    if (pixy_query(sig, raw) == 0U)
    {
        return 0U;
    }
    if ((raw[0] == 0U) || (raw[3] < MIN_W) || (raw[4] < MIN_H))
    {
        return 1U;
    }
    blob->seen = 1U;
    blob->x = raw[1];
    blob->y = raw[2];
    blob->w = raw[3];
    blob->h = raw[4];
    return 1U;
}

uint8_t pixy_inside(float x, float y)
{
    const float *px;
    const float *py;
    int i;

    if (cal_valid != 0U)
    {
        px = cal_px;
        py = cal_py;
    }
    else if (CAL_SAVED != 0)
    {
        px = CAL_PX;
        py = CAL_PY;
    }
    else
    {
        return 1U;
    }
    for (i = 0; i < 4; ++i)
    {
        int j = (i + 1) & 3;
        float ex = px[j] - px[i];
        float ey = py[j] - py[i];
        float vx = x - px[i];
        float vy = y - py[i];
        float c = (ex * vy) - (ey * vx);
        float len2;

        /* Inside this quad, c is negative. Allow 30 px past an edge. */
        if (c <= 0.0f)
        {
            continue;
        }
        len2 = (ex * ex) + (ey * ey);
        if ((c * c) > (30.0f * 30.0f * len2))
        {
            return 0U;
        }
    }
    return 1U;
}

static double dabs(double v)
{
    return (v < 0.0) ? -v : v;
}

static uint8_t solve8(double a[8][9], double out[8])
{
    int col;
    int row;
    int k;

    for (col = 0; col < 8; ++col)
    {
        int best = col;

        for (row = col + 1; row < 8; ++row)
        {
            if (dabs(a[row][col]) > dabs(a[best][col]))
            {
                best = row;
            }
        }
        if (dabs(a[best][col]) < 1e-12)
        {
            return 0U;
        }
        if (best != col)
        {
            for (k = 0; k < 9; ++k)
            {
                double t = a[col][k];
                a[col][k] = a[best][k];
                a[best][k] = t;
            }
        }
        for (row = 0; row < 8; ++row)
        {
            double f;

            if (row == col)
            {
                continue;
            }
            f = a[row][col] / a[col][col];
            for (k = col; k < 9; ++k)
            {
                a[row][k] -= f * a[col][k];
            }
        }
    }
    for (k = 0; k < 8; ++k)
    {
        out[k] = a[k][8] / a[k][k];
    }
    return 1U;
}

static void map_raw(float u, float v, float *out_x, float *out_y)
{
    double d = (homog[6] * (double)u) + (homog[7] * (double)v) + 1.0;

    *out_x = (float)(((homog[0] * (double)u) + (homog[1] * (double)v) + homog[2]) / d);
    *out_y = (float)(((homog[3] * (double)u) + (homog[4] * (double)v) + homog[5]) / d);
}

static uint8_t build_homography(void)
{
    const float fx[4] = {0.0f, SQUARE_IN, SQUARE_IN, 0.0f};
    const float fy[4] = {0.0f, 0.0f, SQUARE_IN, SQUARE_IN};
    double a[8][9];
    double h[8];
    int i;
    int k;

    for (i = 0; i < 4; ++i)
    {
        double u = (double)cal_px[i];
        double v = (double)cal_py[i];
        double x = (double)fx[i];
        double y = (double)fy[i];
        double r1[9] = {u, v, 1.0, 0.0, 0.0, 0.0, -u * x, -v * x, x};
        double r2[9] = {0.0, 0.0, 0.0, u, v, 1.0, -u * y, -v * y, y};

        for (k = 0; k < 9; ++k)
        {
            a[2 * i][k] = r1[k];
            a[(2 * i) + 1][k] = r2[k];
        }
    }
    if (solve8(a, h) == 0U)
    {
        return 0U;
    }
    for (i = 0; i < 8; ++i)
    {
        homog[i] = h[i];
    }
    homog[8] = 1.0;
    map_raw(IMG_CX, IMG_CY, &nadir_x, &nadir_y);
    return 1U;
}

uint8_t pixy_calibrated(void)
{
    return cal_valid;
}

void pixy_pixel_to_floor(float u, float v, float *x_in, float *y_in)
{
    float mx;
    float my;
    float k = (CAM_HEIGHT_CM - OBJ_HEIGHT_CM) / (CAM_HEIGHT_CM - CAL_OBJ_HEIGHT_CM);

    map_raw(u, v, &mx, &my);
    *x_in = nadir_x + ((mx - nadir_x) * k);
    *y_in = nadir_y + ((my - nadir_y) * k);
}

static int uart_getc_wait(void)
{
    int c;

    for (;;)
    {
        c = uart_getc_nb();
        if (c >= 0)
        {
            return c;
        }
    }
}

static void wait_for_key(void)
{
    int c;

    while (uart_getc_nb() >= 0)
    {
    }
    for (;;)
    {
        c = uart_getc_wait();
        if ((c != '\r') && (c != '\n'))
        {
            break;
        }
    }
    XMC_Delay(50);
    while (uart_getc_nb() >= 0)
    {
    }
}

static uint8_t average_point(float *ax, float *ay)
{
    float sx = 0.0f;
    float sy = 0.0f;
    int n = 0;
    uint32_t t0 = pixy_ms();

    while ((n < CAL_SAMPLES) && ((pixy_ms() - t0) < 5000U))
    {
        pixy_blob_t blob;
        uint8_t found = 0U;

        if ((pixy_read(1U, &blob) != 0U) && (blob.seen != 0U))
        {
            found = 1U;
        }
        else if ((pixy_read(2U, &blob) != 0U) && (blob.seen != 0U))
        {
            found = 1U;
        }
        if (found != 0U)
        {
            sx += (float)blob.x;
            sy += (float)blob.y;
            n++;
        }
        XMC_Delay(40);
    }
    if (n < (CAL_SAMPLES / 2))
    {
        return 0U;
    }
    *ax = sx / (float)n;
    *ay = sy / (float)n;
    return 1U;
}

static void print_saved(void)
{
    char num[16];
    int i;

    uart_write_line("const bool CAL_SAVED = true;");
    uart_write("const float CAL_PX[4] = {");
    for (i = 0; i < 4; ++i)
    {
        fmt_tenth(num, sizeof(num), cal_px[i]);
        uart_write(num);
        uart_write("f");
        if (i < 3)
        {
            uart_write(", ");
        }
    }
    uart_write_line("};");
    uart_write("const float CAL_PY[4] = {");
    for (i = 0; i < 4; ++i)
    {
        fmt_tenth(num, sizeof(num), cal_py[i]);
        uart_write(num);
        uart_write("f");
        if (i < 3)
        {
            uart_write(", ");
        }
    }
    uart_write_line("};");
}

void pixy_calibrate(void)
{
    int i;

    uart_write_line("");
    uart_write_line("=== CALIBRATION ===");
    uart_write_line("Put the container (pink or green) exactly on each corner of the 20in square.");
    uart_write_line("Type n and press Enter when it is in place.");
    for (i = 0; i < 4; ++i)
    {
        uint8_t done = 0U;

        while (done == 0U)
        {
            float ax;
            float ay;
            char num[16];

            uart_write("Place it on ");
            uart_write_line(CORNER_NAMES[i]);
            wait_for_key();
            if (average_point(&ax, &ay) != 0U)
            {
                cal_px[i] = ax;
                cal_py[i] = ay;
                fmt_tenth(num, sizeof(num), ax);
                uart_write("  got px=(");
                uart_write(num);
                uart_write(",");
                fmt_tenth(num, sizeof(num), ay);
                uart_write(num);
                uart_write_line(")");
                done = 1U;
            }
            else
            {
                uart_write_line("  Pixy did not see it. Check it is boxed in PixyMon, then try again.");
            }
        }
    }
    if (build_homography() != 0U)
    {
        cal_valid = 1U;
        uart_write_line("Calibration done. Paste these 3 lines into pixy.c to keep it after reset:");
        print_saved();
    }
    else
    {
        cal_valid = 0U;
        uart_write_line("Calibration failed (corners too close or in a line). Type c to redo.");
    }
    uart_write_line("");
}

void pixy_init(void)
{
    int i;

    soft_i2c_init(&pixy_bus);
    cal_valid = 0U;
    if (CAL_SAVED != 0)
    {
        for (i = 0; i < 4; ++i)
        {
            cal_px[i] = CAL_PX[i];
            cal_py[i] = CAL_PY[i];
        }
        if (build_homography() != 0U)
        {
            cal_valid = 1U;
            uart_write_line("Using saved calibration.");
        }
        else
        {
            uart_write_line("Saved calibration is bad. Type c to calibrate.");
        }
    }
    else
    {
        uart_write_line("Not calibrated yet. Type c and press Enter to calibrate.");
    }
}
