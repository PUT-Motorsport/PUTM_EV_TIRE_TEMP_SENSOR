/**
 * MLX90621 (16x4 px) thermal camera driver over I2C.
 * Formulas follow the MLX90621 datasheet. Calibration parameters are
 * computed once in MLX_Init, the frame loop is float-only.
 */
#ifndef MLX90621_H
#define MLX90621_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g0xx_hal.h"
#include <stdint.h>

#define MLX_ROWS          4
#define MLX_COLS          16
#define MLX_PIXELS        (MLX_ROWS * MLX_COLS)
#define MLX_FRAME_WORDS   66          /* 64 px + PTAT + compensation pixel */
#define MLX_IDX_PTAT      64
#define MLX_IDX_CP        65

#define MLX_EEPROM_SIZE   256
#define MLX_EEPROM_ADDR   0x50
#define MLX_RAM_ADDR      0x60

#define MLX_CFG_POR_FLAG  0x0400u     /* cleared by the sensor after a brown-out */

typedef enum {
    MLX_OK = 0,
    MLX_ERR_I2C,
    MLX_ERR_TIMEOUT,
    MLX_ERR_EEPROM,    /* EEPROM blank or two reads differ */
    MLX_ERR_VERIFY,    /* cfg/trim read back != written */
    MLX_ERR_POR,       /* sensor lost its configuration */
    MLX_ERR_RANGE,     /* Ta / To physically impossible */
} mlx_status_t;

typedef struct {
    float vth25, kt1, kt2;
    float ai[MLX_PIXELS];
    float bi[MLX_PIXELS];
    float alpha[MLX_PIXELS];          /* already reduced by tgc * alpha_cp */
    float cp_a, cp_b;
    float tgc, ks_ta, ks4, emissivity;
} mlx_params_t;

typedef struct {
    uint32_t frames_ok;
    uint32_t i2c_errors;
    uint32_t reinits;
    uint32_t last_hal_error;          /* hi2c->ErrorCode of the last failure */
} mlx_stats_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t      ee[MLX_EEPROM_SIZE];
    mlx_params_t p;
    uint16_t     cfg;
    uint16_t     trim;
    uint8_t      resolution;          /* 0..3 = 15..18 bit */
    uint8_t      ready;
    uint8_t      error_streak;
    uint16_t     frame[MLX_FRAME_WORDS];
    float        ta;
    float        to[MLX_PIXELS];      /* NaN = invalid pixel */
    uint8_t      bad_pixels;
    mlx_stats_t  stats;               /* survives MLX_Init */
} mlx_t;

/* Read EEPROM twice, write + verify trim and config, compute parameters,
   wait for the first frame. */
mlx_status_t MLX_Init(mlx_t *m, I2C_HandleTypeDef *hi2c);

/* One measurement: (re)init if needed, read frame, calculate.
   After 3 failures in a row the next call re-initialises the sensor. */
mlx_status_t MLX_Update(mlx_t *m, I2C_HandleTypeDef *hi2c);

mlx_status_t MLX_ReadFrame(mlx_t *m);
mlx_status_t MLX_Calculate(mlx_t *m);
mlx_status_t MLX_ReadConfig(mlx_t *m, uint16_t *cfg);
mlx_status_t MLX_ReadTrim(mlx_t *m, uint16_t *trim);

uint32_t     MLX_FramePeriodMs(uint16_t cfg);
const char  *MLX_StatusStr(mlx_status_t s);

/* Sensor RAM is column-major: 4 rows per column. */
static inline int MLX_Index(int row, int col) { return row + col * MLX_ROWS; }

#ifdef __cplusplus
}
#endif

#endif /* MLX90621_H */
