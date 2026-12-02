#include "mlx90621.h"
#include "i2c.h"

#include <math.h>
#include <string.h>

/* RAM commands and registers */
#define CMD_READ          0x02
#define CMD_WRITE_CFG     0x03
#define CMD_WRITE_TRIM    0x04
#define CHECK_CFG         0x55        /* value subtracted from each byte of a config write */
#define CHECK_TRIM        0xAA        /* value subtracted from each byte of a trim write */
#define REG_FRAME         0x00
#define REG_CFG           0x92
#define REG_TRIM          0x93

/* EEPROM layout. Multi-byte values are little endian. */
#define EE_DELTA_AI       0x00        /* per-pixel tables, MLX_PIXELS bytes each */
#define EE_BI             0x40
#define EE_DELTA_ALPHA    0x80
#define EE_KS_SCALE       0xC0
#define EE_KS4            0xC4
#define EE_A_COMMON       0xD0
#define EE_KT_SCALE       0xD2
#define EE_CP_A           0xD3
#define EE_CP_B           0xD5
#define EE_ALPHA_CP       0xD6
#define EE_TGC            0xD8
#define EE_AI_BI_SCALE    0xD9
#define EE_VTH25          0xDA
#define EE_KT1            0xDC
#define EE_KT2            0xDE
#define EE_ALPHA0         0xE0
#define EE_ALPHA0_SCALE   0xE2
#define EE_DALPHA_SCALE   0xE3
#define EE_EMISSIVITY     0xE4
#define EE_KS_TA          0xE6
#define EE_CFG            0xF5
#define EE_TRIM           0xF7

#define EE_TIMEOUT_MS     100U
#define XFER_TIMEOUT_MS   50U
#define POR_DELAY_MS      5U
#define FIRST_FRAME_MARGIN_MS 20U
#define EE_RETRIES        3
#define MAX_ERROR_STREAK  3

#define CFG_READONLY_BITS 0x0300u     /* "measurement running" flags */
#define TRIM_VALUE_MASK   0x7Fu

#define TA_MIN   (-40.0f)
#define TA_MAX   (125.0f)
#define TO_MIN   (-50.0f)
#define TO_MAX   (300.0f)
#define KELVIN   273.15f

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
    if (HAL_I2C_Mem_Read(m->hi2c, MLX_EEPROM_ADDR << 1, 0, I2C_MEMADD_SIZE_8BIT, buf, MLX_EEPROM_SIZE, EE_TIMEOUT_MS) != HAL_OK)
        return fail(m, MLX_ERR_I2C);
    return MLX_OK;
}

mlx_status_t MLX_ReadConfig(mlx_t *m, uint16_t *cfg) { return ram_read(m, REG_CFG, 0, 1, cfg); }
mlx_status_t MLX_ReadTrim(mlx_t *m, uint16_t *trim)  { return ram_read(m, REG_TRIM, 0, 1, trim); }

/* ------------------------------------------------------------------ */
/* Initialisation                                                      */
/* ------------------------------------------------------------------ */

static int16_t  s16(const uint8_t *ee, int lo) { return (int16_t)(ee[lo] | (ee[lo + 1] << 8)); }
static uint16_t u16(const uint8_t *ee, int lo) { return (uint16_t)(ee[lo] | (ee[lo + 1] << 8)); }
static float    pow2(int exponent)             { return ldexpf(1.0f, exponent); }

static int eeprom_valid(const uint8_t *ee)
{
    int ff = 0, zero = 0;
    for (int i = 0; i < MLX_EEPROM_SIZE; i++) {
        ff += (ee[i] == 0xFF);
        zero += (ee[i] == 0x00);
    }
    return ff < 200 && zero < 200 && s16(ee, EE_KT1) != 0 && s16(ee, EE_KT2) != 0 && u16(ee, EE_ALPHA0) != 0;
}

/* The sensor has no CRC, so the EEPROM counts as good when two reads match. */
static mlx_status_t read_eeprom(mlx_t *m)
{
    static uint8_t second[MLX_EEPROM_SIZE];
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

static mlx_status_t configure_sensor(mlx_t *m)
{
    const uint16_t trim = m->ee[EE_TRIM];
    const uint16_t cfg  = u16(m->ee, EE_CFG) | MLX_CFG_POR_FLAG;
    mlx_status_t st;

    if ((st = reg_write(m, CMD_WRITE_TRIM, CHECK_TRIM, trim)) != MLX_OK) return st;
    if ((st = reg_write(m, CMD_WRITE_CFG, CHECK_CFG, cfg)) != MLX_OK) return st;
    if ((st = MLX_ReadTrim(m, &m->trim)) != MLX_OK) return st;
    if ((st = MLX_ReadConfig(m, &m->cfg)) != MLX_OK) return st;

    if ((m->trim & TRIM_VALUE_MASK) != (trim & TRIM_VALUE_MASK) ||
        (m->cfg & ~CFG_READONLY_BITS) != (cfg & ~CFG_READONLY_BITS)) {
        return MLX_ERR_VERIFY;
    }
    return MLX_OK;
}

static void extract_params(mlx_t *m)
{
    const uint8_t *ee = m->ee;
    mlx_params_t *p = &m->p;
    const float res_scale = (float)(1u << (3 - m->resolution));

    p->vth25 = s16(ee, EE_VTH25) / res_scale;
    p->kt1   = s16(ee, EE_KT1) / (pow2(ee[EE_KT_SCALE] >> 4) * res_scale);
    p->kt2   = s16(ee, EE_KT2) / (pow2((ee[EE_KT_SCALE] & 0x0F) + 10) * res_scale);

    const int   a_common   = s16(ee, EE_A_COMMON);
    const int   ai_shift   = ee[EE_AI_BI_SCALE] >> 4;
    const float bi_div     = pow2(ee[EE_AI_BI_SCALE] & 0x0F) * res_scale;
    const float alpha0_div = pow2(ee[EE_ALPHA0_SCALE]);
    const float dalpha_div = pow2(ee[EE_DALPHA_SCALE]);
    const float alpha0     = u16(ee, EE_ALPHA0) / alpha0_div;
    const float alpha_cp   = u16(ee, EE_ALPHA_CP) / (alpha0_div * res_scale);

    p->cp_a       = s16(ee, EE_CP_A) / res_scale;
    p->cp_b       = (int8_t)ee[EE_CP_B] / bi_div;
    p->tgc        = (int8_t)ee[EE_TGC] / 32.0f;
    p->ks_ta      = s16(ee, EE_KS_TA) / 1048576.0f;
    p->ks4        = (int8_t)ee[EE_KS4] / pow2((ee[EE_KS_SCALE] & 0x0F) + 8);
    p->emissivity = u16(ee, EE_EMISSIVITY) / 32768.0f;
    if (p->emissivity <= 0.0f || p->emissivity > 1.0f) p->emissivity = 1.0f;

    for (int i = 0; i < MLX_PIXELS; i++) {
        p->ai[i]    = (a_common + (ee[EE_DELTA_AI + i] << ai_shift)) / res_scale;
        p->bi[i]    = (int8_t)ee[EE_BI + i] / bi_div;
        p->alpha[i] = (alpha0 + ee[EE_DELTA_ALPHA + i] / dalpha_div) / res_scale - p->tgc * alpha_cp;
    }
}

uint32_t MLX_FramePeriodMs(uint16_t cfg)
{
    uint8_t rate = cfg & 0x0F;
    if (rate <= 5)  return 2;         /* 512 Hz */
    if (rate == 15) return 2000;      /* 0.5 Hz */
    return 1000u >> (14 - rate);      /* 6 = 256 Hz ... 14 = 1 Hz */
}

mlx_status_t MLX_Init(mlx_t *m, I2C_HandleTypeDef *hi2c)
{
    const mlx_stats_t stats = m->stats;
    mlx_status_t st;

    memset(m, 0, sizeof(*m));
    m->hi2c = hi2c;
    m->stats = stats;

    HAL_Delay(POR_DELAY_MS);

    if ((st = read_eeprom(m)) != MLX_OK) return st;
    if ((st = configure_sensor(m)) != MLX_OK) return st;

    m->resolution = (m->cfg >> 4) & 0x03;
    extract_params(m);

    HAL_Delay(MLX_FramePeriodMs(m->cfg) + FIRST_FRAME_MARGIN_MS);
    m->ready = 1;
    return MLX_OK;
}

/* ------------------------------------------------------------------ */
/* Measurement                                                         */
/* ------------------------------------------------------------------ */

mlx_status_t MLX_ReadFrame(mlx_t *m)
{
    mlx_status_t st = MLX_ReadConfig(m, &m->cfg);
    if (st != MLX_OK) return st;
    if (!(m->cfg & MLX_CFG_POR_FLAG)) {
        m->ready = 0;
        return MLX_ERR_POR;
    }
    return ram_read(m, REG_FRAME, 1, MLX_FRAME_WORDS, m->frame);
}

/* Terms of the pixel formula that are the same for a whole frame. */
typedef struct {
    float dta;           /* Ta - 25 C */
    float ta4;           /* Ta^4 in kelvin */
    float v_cp;          /* compensated compensation pixel */
    float ks_ta_factor;
    float ks4_factor;
} frame_terms_t;

static float ambient_temperature(const mlx_t *m)
{
    const mlx_params_t *p = &m->p;
    const float ptat = m->frame[MLX_IDX_PTAT];
    const float disc = p->kt1 * p->kt1 - 4.0f * p->kt2 * (p->vth25 - ptat);

    return (disc >= 0.0f) ? (-p->kt1 + sqrtf(disc)) / (2.0f * p->kt2) + 25.0f : NAN;
}

static frame_terms_t frame_terms(const mlx_t *m)
{
    const mlx_params_t *p = &m->p;
    const float ta_k = m->ta + KELVIN;
    frame_terms_t t;

    t.dta = m->ta - 25.0f;
    t.ta4 = ta_k * ta_k * ta_k * ta_k;
    t.v_cp = (int16_t)m->frame[MLX_IDX_CP] - (p->cp_a + p->cp_b * t.dta);
    t.ks_ta_factor = 1.0f + p->ks_ta * t.dta;
    t.ks4_factor = 1.0f - p->ks4 * KELVIN;
    return t;
}

/* Object temperature of one pixel, NaN if the formula has no real result. */
static float pixel_temperature(const mlx_t *m, const frame_terms_t *t, int i)
{
    const mlx_params_t *p = &m->p;
    const float v_ir = ((int16_t)m->frame[i] - (p->ai[i] + p->bi[i] * t->dta) - p->tgc * t->v_cp) / p->emissivity;
    const float a    = p->alpha[i] * t->ks_ta_factor;
    const float a3   = a * a * a;
    const float sx4  = a3 * v_ir + a3 * a * t->ta4;
    const float sx   = (sx4 > 0.0f) ? p->ks4 * sqrtf(sqrtf(sx4)) : NAN;
    const float t4   = v_ir / (a * t->ks4_factor + sx) + t->ta4;

    return (t4 > 0.0f) ? sqrtf(sqrtf(t4)) - KELVIN : NAN;
}

mlx_status_t MLX_Calculate(mlx_t *m)
{
    m->ta = ambient_temperature(m);

    if (!(m->ta >= TA_MIN && m->ta <= TA_MAX)) {      /* also catches NaN */
        for (int i = 0; i < MLX_PIXELS; i++) m->to[i] = NAN;
        m->bad_pixels = MLX_PIXELS;
        return MLX_ERR_RANGE;
    }

    const frame_terms_t terms = frame_terms(m);

    m->bad_pixels = 0;
    for (int i = 0; i < MLX_PIXELS; i++) {
        const float to = pixel_temperature(m, &terms, i);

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
