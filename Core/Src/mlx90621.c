#include "mlx90621.h"
#include "i2c.h"

#include <math.h>
#include <string.h>

#define CMD_READ          0x02
#define CMD_WRITE_CFG     0x03
#define CMD_WRITE_TRIM    0x04
#define REG_CFG           0x92
#define REG_TRIM          0x93

#define EE_TIMEOUT_MS     100U
#define XFER_TIMEOUT_MS   50U
#define EE_RETRIES        3
#define MAX_ERROR_STREAK  3

#define CFG_READONLY_BITS 0x0300u     /* "measurement running" flags */

#define TA_MIN   (-40.0f)
#define TA_MAX   (125.0f)
#define TO_MIN   (-50.0f)
#define TO_MAX   (300.0f)

/* ------------------------------------------------------------------ */
/* I2C                                                                 */
/* ------------------------------------------------------------------ */

/* After an error HAL can stay BUSY forever - reset the peripheral. */
static mlx_status_t fail(mlx_t *m, mlx_status_t st)
{
    m->stats.i2c_errors++;
    m->stats.last_hal_error = m->hi2c->ErrorCode;
    HAL_I2C_DeInit(m->hi2c);
    MX_I2C2_Init();
    return st;
}

static mlx_status_t wait_ready(mlx_t *m)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_I2C_GetState(m->hi2c) != HAL_I2C_STATE_READY) {
        if (HAL_GetTick() - t0 > XFER_TIMEOUT_MS) return MLX_ERR_TIMEOUT;
    }
    return (m->hi2c->ErrorCode == HAL_I2C_ERROR_NONE) ? MLX_OK : MLX_ERR_I2C;
}

/* RAM read needs a REPEATED START between command and data,
   which only the sequential (IT) HAL API can do. */
static mlx_status_t ram_read(mlx_t *m, uint8_t start, uint8_t step, uint8_t count, uint16_t *out)
{
    uint8_t cmd[4] = { CMD_READ, start, step, count };
    uint8_t rx[MLX_FRAME_WORDS * 2];
    const uint16_t addr = MLX_RAM_ADDR << 1;
    mlx_status_t st;

    if (count > MLX_FRAME_WORDS) return MLX_ERR_RANGE;
    if (wait_ready(m) == MLX_ERR_TIMEOUT) return fail(m, MLX_ERR_TIMEOUT);

    if (HAL_I2C_Master_Seq_Transmit_IT(m->hi2c, addr, cmd, sizeof(cmd), I2C_FIRST_FRAME) != HAL_OK)
        return fail(m, MLX_ERR_I2C);
    if ((st = wait_ready(m)) != MLX_OK) return fail(m, st);

    if (HAL_I2C_Master_Seq_Receive_IT(m->hi2c, addr, rx, (uint16_t)(count * 2U), I2C_LAST_FRAME) != HAL_OK)
        return fail(m, MLX_ERR_I2C);
    if ((st = wait_ready(m)) != MLX_OK) return fail(m, st);

    for (int i = 0; i < count; i++) {
        out[i] = (uint16_t)(rx[2 * i] | (rx[2 * i + 1] << 8));
    }
    return MLX_OK;
}

/* Frame: cmd, LSB - check, LSB, MSB - check, MSB */
static mlx_status_t reg_write(mlx_t *m, uint8_t cmd, uint8_t check, uint16_t value)
{
    uint8_t lsb = value & 0xFF, msb = value >> 8;
    uint8_t buf[5] = { cmd, (uint8_t)(lsb - check), lsb, (uint8_t)(msb - check), msb };

    if (HAL_I2C_Master_Transmit(m->hi2c, MLX_RAM_ADDR << 1, buf, sizeof(buf), XFER_TIMEOUT_MS) != HAL_OK)
        return fail(m, MLX_ERR_I2C);
    return MLX_OK;
}

static mlx_status_t ee_read(mlx_t *m, uint8_t *buf)
{
    if (HAL_I2C_Mem_Read(m->hi2c, MLX_EEPROM_ADDR << 1, 0, I2C_MEMADD_SIZE_8BIT, buf, 256, EE_TIMEOUT_MS) != HAL_OK)
        return fail(m, MLX_ERR_I2C);
    return MLX_OK;
}

mlx_status_t MLX_ReadConfig(mlx_t *m, uint16_t *cfg) { return ram_read(m, REG_CFG, 0, 1, cfg); }
mlx_status_t MLX_ReadTrim(mlx_t *m, uint16_t *trim)  { return ram_read(m, REG_TRIM, 0, 1, trim); }

/* ------------------------------------------------------------------ */
/* Calibration                                                         */
/* ------------------------------------------------------------------ */

static int16_t  s16(const uint8_t *ee, int lo) { return (int16_t)(ee[lo] | (ee[lo + 1] << 8)); }
static uint16_t u16(const uint8_t *ee, int lo) { return (uint16_t)(ee[lo] | (ee[lo + 1] << 8)); }

static int eeprom_valid(const uint8_t *ee)
{
    int ff = 0, zero = 0;
    for (int i = 0; i < 256; i++) {
        ff += (ee[i] == 0xFF);
        zero += (ee[i] == 0x00);
    }
    return ff < 200 && zero < 200 && s16(ee, 0xDC) != 0 && s16(ee, 0xDE) != 0 && u16(ee, 0xE0) != 0;
}

static void extract_params(mlx_t *m)
{
    const uint8_t *ee = m->ee;
    mlx_params_t *p = &m->p;
    const float rs = (float)(1u << (3 - m->resolution));

    p->vth25 = s16(ee, 0xDA) / rs;
    p->kt1   = s16(ee, 0xDC) / (ldexpf(1.0f, ee[0xD2] >> 4) * rs);
    p->kt2   = s16(ee, 0xDE) / (ldexpf(1.0f, (ee[0xD2] & 0x0F) + 10) * rs);

    const int   a_common = s16(ee, 0xD0);
    const int   da_scale = ee[0xD9] >> 4;
    const float bi_div   = ldexpf(1.0f, ee[0xD9] & 0x0F) * rs;
    const float a0_div   = ldexpf(1.0f, ee[0xE2]);
    const float da_div   = ldexpf(1.0f, ee[0xE3]);
    const float alpha0   = u16(ee, 0xE0) / a0_div;
    const float alpha_cp = u16(ee, 0xD6) / (a0_div * rs);

    p->cp_a       = s16(ee, 0xD3) / rs;
    p->cp_b       = (int8_t)ee[0xD5] / bi_div;
    p->tgc        = (int8_t)ee[0xD8] / 32.0f;
    p->ks_ta      = s16(ee, 0xE6) / 1048576.0f;
    p->ks4        = (int8_t)ee[0xC4] / ldexpf(1.0f, (ee[0xC0] & 0x0F) + 8);
    p->emissivity = u16(ee, 0xE4) / 32768.0f;
    if (p->emissivity <= 0.0f || p->emissivity > 1.0f) p->emissivity = 1.0f;

    for (int i = 0; i < MLX_PIXELS; i++) {
        p->ai[i]    = (a_common + (ee[i] << da_scale)) / rs;
        p->bi[i]    = (int8_t)ee[0x40 + i] / bi_div;
        p->alpha[i] = (alpha0 + ee[0x80 + i] / da_div) / rs - p->tgc * alpha_cp;
    }
}

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */

uint32_t MLX_FramePeriodMs(uint16_t cfg)
{
    uint8_t rr = cfg & 0x0F;
    if (rr <= 5)  return 2;           /* 512 Hz */
    if (rr == 15) return 2000;        /* 0.5 Hz */
    return 1000u >> (14 - rr);        /* 6 = 256 Hz ... 14 = 1 Hz */
}

static mlx_status_t read_eeprom(mlx_t *m)
{
    static uint8_t second[256];      /* the sensor has no CRC - compare two reads */
    mlx_status_t st = MLX_ERR_EEPROM;

    for (int attempt = 0; attempt < EE_RETRIES; attempt++) {
        if (ee_read(m, m->ee) != MLX_OK || ee_read(m, second) != MLX_OK) {
            st = MLX_ERR_I2C;
        } else if (memcmp(m->ee, second, sizeof(second)) == 0 && eeprom_valid(m->ee)) {
            return MLX_OK;
        } else {
            st = MLX_ERR_EEPROM;
        }
    }
    return st;
}

mlx_status_t MLX_Init(mlx_t *m, I2C_HandleTypeDef *hi2c)
{
    const mlx_stats_t stats = m->stats;
    mlx_status_t st;

    memset(m, 0, sizeof(*m));
    m->hi2c = hi2c;
    m->stats = stats;

    HAL_Delay(5);                     /* >= 5 ms after POR */

    if ((st = read_eeprom(m)) != MLX_OK) return st;

    const uint16_t trim = m->ee[0xF7];
    const uint16_t cfg  = u16(m->ee, 0xF5) | MLX_CFG_POR_FLAG;
    if ((st = reg_write(m, CMD_WRITE_TRIM, 0xAA, trim)) != MLX_OK) return st;
    if ((st = reg_write(m, CMD_WRITE_CFG, 0x55, cfg)) != MLX_OK) return st;

    if ((st = MLX_ReadTrim(m, &m->trim)) != MLX_OK) return st;
    if ((st = MLX_ReadConfig(m, &m->cfg)) != MLX_OK) return st;
    if ((m->trim & 0x7F) != (trim & 0x7F) ||
        (m->cfg & ~CFG_READONLY_BITS) != (cfg & ~CFG_READONLY_BITS)) {
        return MLX_ERR_VERIFY;
    }

    m->resolution = (m->cfg >> 4) & 0x03;
    extract_params(m);

    HAL_Delay(MLX_FramePeriodMs(m->cfg) + 20);   /* first full frame */
    m->ready = 1;
    return MLX_OK;
}

mlx_status_t MLX_ReadFrame(mlx_t *m)
{
    mlx_status_t st = MLX_ReadConfig(m, &m->cfg);
    if (st != MLX_OK) return st;
    if (!(m->cfg & MLX_CFG_POR_FLAG)) {
        m->ready = 0;
        return MLX_ERR_POR;
    }
    return ram_read(m, 0x00, 1, MLX_FRAME_WORDS, m->frame);
}

mlx_status_t MLX_Calculate(mlx_t *m)
{
    const mlx_params_t *p = &m->p;

    const float ptat = m->frame[MLX_IDX_PTAT];
    const float disc = p->kt1 * p->kt1 - 4.0f * p->kt2 * (p->vth25 - ptat);
    m->ta = (disc >= 0.0f) ? (-p->kt1 + sqrtf(disc)) / (2.0f * p->kt2) + 25.0f : NAN;

    if (!(m->ta >= TA_MIN && m->ta <= TA_MAX)) {      /* also catches NaN */
        for (int i = 0; i < MLX_PIXELS; i++) m->to[i] = NAN;
        m->bad_pixels = MLX_PIXELS;
        return MLX_ERR_RANGE;
    }

    const float dta  = m->ta - 25.0f;
    const float ta_k = m->ta + 273.15f;
    const float ta4  = ta_k * ta_k * ta_k * ta_k;
    const float v_cp = (int16_t)m->frame[MLX_IDX_CP] - (p->cp_a + p->cp_b * dta);
    const float ks_ta_factor = 1.0f + p->ks_ta * dta;
    const float ks4_factor   = 1.0f - p->ks4 * 273.15f;

    m->bad_pixels = 0;
    for (int i = 0; i < MLX_PIXELS; i++) {
        const float v_ir = ((int16_t)m->frame[i] - (p->ai[i] + p->bi[i] * dta) - p->tgc * v_cp) / p->emissivity;
        const float a    = p->alpha[i] * ks_ta_factor;
        const float a3   = a * a * a;
        const float sx4  = a3 * v_ir + a3 * a * ta4;
        const float sx   = (sx4 > 0.0f) ? p->ks4 * sqrtf(sqrtf(sx4)) : NAN;
        const float t4   = v_ir / (a * ks4_factor + sx) + ta4;
        const float to   = (t4 > 0.0f) ? sqrtf(sqrtf(t4)) - 273.15f : NAN;

        if (to >= TO_MIN && to <= TO_MAX) {
            m->to[i] = to;
        } else {
            m->to[i] = NAN;
            m->bad_pixels++;
        }
    }
    if (m->bad_pixels == 0) m->stats.frames_ok++;
    return (m->bad_pixels == MLX_PIXELS) ? MLX_ERR_RANGE : MLX_OK;
}

mlx_status_t MLX_Update(mlx_t *m, I2C_HandleTypeDef *hi2c)
{
    mlx_status_t st = MLX_OK;

    if (!m->ready) {
        m->stats.reinits++;
        st = MLX_Init(m, hi2c);
    }
    if (st == MLX_OK) st = MLX_ReadFrame(m);
    if (st == MLX_OK) st = MLX_Calculate(m);

    if (st == MLX_OK) {
        m->error_streak = 0;
    } else if (++m->error_streak >= MAX_ERROR_STREAK) {
        m->ready = 0;
    }
    return st;
}

const char *MLX_StatusStr(mlx_status_t s)
{
    static const char *names[] = { "OK", "I2C", "TIMEOUT", "EEPROM", "VERIFY", "POR", "RANGE" };
    return ((unsigned)s < sizeof(names) / sizeof(names[0])) ? names[s] : "?";
}
