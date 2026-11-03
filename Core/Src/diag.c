/**
 * UART diagnostics of the Tire Temp Sensor.
 *
 * USART5 on PB0/PB1 (TX/RX swapped in usart.c), ST-Link VCP, 115200 8N1.
 * Reads application state from `tts` (main.h). Single-character commands:
 *
 *   p  ping              d  board status report     t  sensor self-test
 *   i  MCU info          a  auto report every 10 s  f  4x16 temperature table
 *   s  I2C scan          c  sensor registers        x  machine dump (tools/tts_check.py)
 *   r  sensor re-init    q/n heartbeat off/on       v/w frame stream on/off
 *
 * The output format is parsed by tools/tts_check.py - keep them in sync.
 */
#include "main.h"
#include "usart.h"
#include "i2c.h"
#include "fdcan.h"
#include "stm32g0xx_ll_adc.h"   /* VREFINT / temperature sensor calibration addresses */

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define STATUS_PERIOD_MS  10000U
#define RX_BUF_SIZE       64U     /* power of two */

static uint32_t reset_flags;
static int heartbeat_on = 1;
static int stream_on = 0;
static int status_auto = 1;
static uint32_t next_status;

/* ------------------------------------------------------------------ */
/* Output                                                              */
/* ------------------------------------------------------------------ */

static int uart_ready(void)
{
    return huart5.gState != HAL_UART_STATE_RESET;
}

void Diag_Printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0 || !uart_ready()) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    HAL_UART_Transmit(&huart5, (const uint8_t *)buf, (uint16_t)n, 50);
}

/* Register-level write: works in HardFault and with interrupts disabled. */
void Diag_Panic(const char *msg)
{
    if (!uart_ready()) return;
    const char *parts[] = { "\r\n!!! ", msg, "\r\n" };
    for (int i = 0; i < 3; i++) {
        for (const char *s = parts[i]; *s; s++) {
            for (uint32_t guard = 100000; !(USART5->ISR & USART_ISR_TXE_TXFNF) && guard; guard--) {}
            USART5->TDR = (uint8_t)*s;
        }
    }
}

/* "-12.3" - nano.specs printf has no float support. buf >= 12 bytes. */
static const char *fmt_t(float t, char *buf)
{
    if (isnan(t)) return strcpy(buf, "nan");
    if (isinf(t)) return strcpy(buf, t > 0 ? "+inf" : "-inf");
    if (t > 99999.0f) t = 99999.0f;
    if (t < -99999.0f) t = -99999.0f;
    int x = (int)lroundf(t * 10.0f);
    snprintf(buf, 12, "%s%u.%u", x < 0 ? "-" : "", (unsigned)abs(x) / 10 % 100000u, (unsigned)abs(x) % 10);
    return buf;
}

/* "TAG,v1,v2,..." in hundredths of a degree */
static void print_fixed100(const char *tag, const float *v, int n)
{
    Diag_Printf("%s", tag);
    for (int i = 0; i < n; i++) {
        if (isnan(v[i])) Diag_Printf(",nan");
        else Diag_Printf(",%ld", lroundf(v[i] * 100.0f));
    }
    Diag_Printf("\r\n");
}

/* ------------------------------------------------------------------ */
/* Input: RX interrupt -> ring buffer (USART5 has no FIFO, polling     */
/* lost characters during computation). The vector is shared with      */
/* USART3/4/6/LPUART1; if CubeMX ever generates it, move this body to  */
/* USER CODE in stm32g0xx_it.c.                                         */
/* ------------------------------------------------------------------ */

static volatile uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint32_t rx_head, rx_tail;

void USART3_4_5_6_LPUART1_IRQHandler(void)
{
    uint32_t isr = USART5->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART5->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    }
    if (isr & USART_ISR_RXNE_RXFNE) {
        uint8_t c = (uint8_t)USART5->RDR;
        uint32_t next = (rx_head + 1U) & (RX_BUF_SIZE - 1U);
        if (next != rx_tail) {
            rx_buf[rx_head] = c;
            rx_head = next;
        }
    }
}

/* Idempotent - survives the second MX_USART5_UART_Init() call. */
static void rx_irq_enable(void)
{
    if (USART5->CR1 & USART_CR1_RXNEIE_RXFNEIE) return;
    USART5->ICR = USART_ICR_ORECF;
    USART5->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    HAL_NVIC_SetPriority(USART3_4_5_6_LPUART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART3_4_5_6_LPUART1_IRQn);
}

static int rx_get(uint8_t *c)
{
    if (rx_tail == rx_head) return 0;
    *c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1U) & (RX_BUF_SIZE - 1U);
    return 1;
}

/* ------------------------------------------------------------------ */
/* Supply voltage and MCU temperature via the internal ADC.            */
/* Registers directly - the ADC is not configured in the .ioc.         */
/* ------------------------------------------------------------------ */

#define ADC_CH_TEMP     12U
#define ADC_CH_VREFINT  13U

static int adc_ready;

static int wait_flag(volatile uint32_t *reg, uint32_t mask, int set)
{
    uint32_t t0 = HAL_GetTick();
    while (((*reg & mask) != 0) != set) {
        if (HAL_GetTick() - t0 > 5U) return 0;
    }
    return 1;
}

static void adc_init(void)
{
    __HAL_RCC_ADC_CLK_ENABLE();
    ADC1->CR = 0;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;             /* PCLK / 2 */
    ADC1->CR |= ADC_CR_ADVREGEN;
    HAL_Delay(1);
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_flag(&ADC1->CR, ADC_CR_ADCAL, 0)) return;
    ADC1->SMPR = 7U;                              /* 160.5 cycles, temp sensor needs >= 5 us */
    ADC1_COMMON->CCR |= ADC_CCR_TSEN | ADC_CCR_VREFEN;
    HAL_Delay(1);
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    adc_ready = wait_flag(&ADC1->ISR, ADC_ISR_ADRDY, 1);
}

static int adc_read_avg(uint32_t channel, uint32_t *out)
{
    uint32_t sum = 0;
    ADC1->ISR = ADC_ISR_CCRDY;
    ADC1->CHSELR = 1UL << channel;
    if (!wait_flag(&ADC1->ISR, ADC_ISR_CCRDY, 1)) return 0;
    for (int i = 0; i < 8; i++) {
        ADC1->CR |= ADC_CR_ADSTART;
        if (!wait_flag(&ADC1->ISR, ADC_ISR_EOC, 1)) return 0;
        sum += ADC1->DR;
    }
    *out = sum / 8U;
    return 1;
}

static int measure_supply(uint32_t *vdd_mv, float *mcu_temp)
{
    uint32_t vref, ts;
    if (!adc_ready || !adc_read_avg(ADC_CH_VREFINT, &vref) || !adc_read_avg(ADC_CH_TEMP, &ts) || vref == 0) {
        return 0;
    }
    *vdd_mv = VREFINT_CAL_VREF * (uint32_t)*VREFINT_CAL_ADDR / vref;

    /* the sensor was calibrated at VDDA = 3.0 V */
    const float ts_3v0 = (float)ts * *vdd_mv / TEMPSENSOR_CAL_VREFANALOG;
    const float cal1 = *TEMPSENSOR_CAL1_ADDR, cal2 = *TEMPSENSOR_CAL2_ADDR;
    *mcu_temp = (ts_3v0 - cal1) * (TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1)
                + TEMPSENSOR_CAL1_TEMP;
    return 1;
}

/* ------------------------------------------------------------------ */
/* Banner and I2C scan                                                 */
/* ------------------------------------------------------------------ */

static void print_reset_cause(void)
{
    static const struct { uint32_t flag; const char *name; } causes[] = {
        { RCC_CSR_PWRRSTF,  "POWER/BOR" }, { RCC_CSR_PINRSTF,  "PIN(NRST)" },
        { RCC_CSR_SFTRSTF,  "SOFTWARE" },  { RCC_CSR_IWDGRSTF, "IWDG" },
        { RCC_CSR_WWDGRSTF, "WWDG" },      { RCC_CSR_LPWRRSTF, "LOWPOWER" },
        { RCC_CSR_OBLRSTF,  "OPTIONBYTE" },
    };
    Diag_Printf("Reset  :");
    for (unsigned i = 0; i < sizeof(causes) / sizeof(causes[0]); i++) {
        if (reset_flags & causes[i].flag) Diag_Printf(" %s", causes[i].name);
    }
    Diag_Printf("\r\n");
}

static void print_banner(void)
{
    Diag_Printf("\r\n==============================\r\n"
                " PUTM EV TIRE TEMP SENSOR\r\n"
                " build %s %s\r\n"
                "==============================\r\n", __DATE__, __TIME__);
    Diag_Printf("MCU    : DEVID 0x%03lX REV 0x%04lX, flash %lu kB\r\n",
                HAL_GetDEVID(), HAL_GetREVID(), (unsigned long)(FLASH_SIZE / 1024U));
    Diag_Printf("UID    : %08lX-%08lX-%08lX\r\n", HAL_GetUIDw2(), HAL_GetUIDw1(), HAL_GetUIDw0());
    Diag_Printf("Clocks : SYSCLK %lu Hz, HCLK %lu Hz, PCLK %lu Hz\r\n",
                HAL_RCC_GetSysClockFreq(), HAL_RCC_GetHCLKFreq(), HAL_RCC_GetPCLK1Freq());
    print_reset_cause();
    Diag_Printf("Uptime : %lu ms\r\n", HAL_GetTick());
    Diag_Printf("Komendy: h = lista komend\r\n\r\n");
}

static void i2c_scan(void)
{
    int found = 0;
    Diag_Printf("I2C2 scan:");
    for (uint16_t addr = 1; addr < 128; addr++) {
        if (HAL_I2C_IsDeviceReady(&hi2c2, addr << 1, 2, 5) == HAL_OK) {
            Diag_Printf(" 0x%02X", addr);
            found++;
        }
    }
    if (found == 0) Diag_Printf(" brak urzadzen! (sprawdz zasilanie/pull-upy/SDA PA12 SCL PA7)");
    Diag_Printf("\r\n  -> %d urzadzen (MLX90621 oczekiwany: 0x50 EEPROM + 0x60 RAM)\r\n", found);
}

/* ------------------------------------------------------------------ */
/* Frame output                                                        */
/* ------------------------------------------------------------------ */

static void print_heartbeat(void)
{
    char tb[12];
    Diag_Printf("#%lu t=%lu sens=%s Ta=%s bad=%u zones=", tts.cycle_cnt, HAL_GetTick(),
                MLX_StatusStr(tts.sensor_status), fmt_t(tts.mlx.ta, tb), tts.mlx.bad_pixels);
    for (int z = 0; z < TTS_ZONES; z++) {
        Diag_Printf("%s%s", fmt_t(tts.zones[z], tb), z < TTS_ZONES - 1 ? "," : "");
    }
    Diag_Printf(" CAN=%s(ok %lu fail %lu) cyc=%lums\r\n", tts.can_last_ok ? "ok" : "FAIL",
                tts.can_tx_ok, tts.can_tx_fail, tts.cycle_ms);
}

static void print_frame_table(void)
{
    char tb[12];
    Diag_Printf("Ta=%s C, To [C] (wiersz x kolumna 0..15):\r\n", fmt_t(tts.mlx.ta, tb));
    for (int r = 0; r < MLX_ROWS; r++) {
        Diag_Printf("  r%d:", r);
        for (int c = 0; c < MLX_COLS; c++) Diag_Printf(" %5s", fmt_t(tts.mlx.to[MLX_Index(r, c)], tb));
        Diag_Printf("\r\n");
    }
    Diag_Printf("  zones:");
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf("  %5s  ", fmt_t(tts.zones[z], tb));
    Diag_Printf("\r\n");
}

static void print_stream(void)
{
    print_fixed100("TA", &tts.mlx.ta, 1);
    print_fixed100("TO", tts.mlx.to, MLX_PIXELS);
    print_fixed100("ZONES", tts.zones, TTS_ZONES);
}

/* Raw data + firmware results of the same frame, so the PC tool can
   recompute everything independently. */
static void print_export(void)
{
    const mlx_t *m = &tts.mlx;

    Diag_Printf("X_BEGIN\r\n");
    Diag_Printf("STAT,%s,%u,%lu,%lu\r\n", MLX_StatusStr(tts.sensor_status), m->bad_pixels,
                m->stats.i2c_errors, m->stats.reinits);
    Diag_Printf("CFG,%04X,%04X,%u\r\n", m->cfg, m->trim, m->resolution);
    Diag_Printf("EE,");
    for (int i = 0; i < 256; i++) Diag_Printf("%02X", m->ee[i]);
    Diag_Printf("\r\nRAW");
    for (int i = 0; i < MLX_FRAME_WORDS; i++) Diag_Printf(",%04X", m->frame[i]);
    Diag_Printf("\r\n");
    print_stream();
    Diag_Printf("CANB");
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf(",%u", tts.zone_bytes[z]);
    Diag_Printf("\r\nX_END\r\n");
}

/* ------------------------------------------------------------------ */
/* Status report                                                       */
/* ------------------------------------------------------------------ */

typedef struct { float min, avg, max; int hottest; } pixel_stats_t;

static pixel_stats_t pixel_stats(const float *to)
{
    pixel_stats_t s = { INFINITY, NAN, -INFINITY, -1 };
    float sum = 0;
    int n = 0;
    for (int i = 0; i < MLX_PIXELS; i++) {
        if (isnan(to[i])) continue;
        if (to[i] > s.max) { s.max = to[i]; s.hottest = i; }
        if (to[i] < s.min) s.min = to[i];
        sum += to[i];
        n++;
    }
    if (n) s.avg = sum / n;
    return s;
}

static void status_mcu(void)
{
    uint32_t vdd;
    float temp;
    char tb[12];

    if (measure_supply(&vdd, &temp)) {
        Diag_Printf("MCU    : VDD %lu.%02lu V %s, temp. MCU %s C, SYSCLK %lu MHz (HSI)\r\n",
                    vdd / 1000, vdd % 1000 / 10,
                    (vdd >= 3135 && vdd <= 3465) ? "[ok]" : "[POZA 3.3V +-5%]",
                    fmt_t(temp, tb), HAL_RCC_GetSysClockFreq() / 1000000);
    } else {
        Diag_Printf("MCU    : ADC nie odpowiada (brak pomiaru VDD/temp)\r\n");
    }
    print_reset_cause();
}

static void status_sensor(void)
{
    mlx_t *m = &tts.mlx;
    char a[12], b[12], c[12];
    uint16_t cfg = 0, trim = 0;
    mlx_status_t cfg_st = MLX_ReadConfig(m, &cfg);
    mlx_status_t trim_st = MLX_ReadTrim(m, &trim);

    Diag_Printf("MLX    : %s, init %s, cfg 0x%04X (%s) trim 0x%02X (%s)\r\n",
                MLX_StatusStr(tts.sensor_status), m->ready ? "tak" : "NIE",
                cfg, MLX_StatusStr(cfg_st), trim & 0xFF, MLX_StatusStr(trim_st));
    Diag_Printf("         %u-bit, odswiezanie %lu ms, flaga POR %s, emisyjnosc %ld/1000\r\n",
                15 + ((cfg >> 4) & 3), MLX_FramePeriodMs(cfg),
                (cfg & MLX_CFG_POR_FLAG) ? "OK" : "SKASOWANA (brown-out!)",
                lroundf(m->p.emissivity * 1000.0f));
    Diag_Printf("         Ta %s C, PTAT %u, CP %d, zle piksele %u/64\r\n",
                fmt_t(m->ta, a), m->frame[MLX_IDX_PTAT], (int16_t)m->frame[MLX_IDX_CP], m->bad_pixels);

    pixel_stats_t s = pixel_stats(m->to);
    if (s.hottest >= 0) {
        Diag_Printf("         To min %s / sr %s / max %s C (max w r%d k%d)\r\n",
                    fmt_t(s.min, a), fmt_t(s.avg, b), fmt_t(s.max, c),
                    s.hottest % MLX_ROWS, s.hottest / MLX_ROWS);
    }
    Diag_Printf("I2C2   : bledy %lu, re-init czujnika %lu, ostatni kod bledu 0x%lX, klatki OK %lu\r\n",
                m->stats.i2c_errors, m->stats.reinits, m->stats.last_hal_error, m->stats.frames_ok);
}

/* Read-only view of the CAN controller - the CAN code itself is untouched. */
static void status_can(void)
{
    static const char *lec_names[] = { "brak", "STUFF", "FORM", "ACK", "BIT1", "BIT0", "CRC", "bez zmian" };
    char tb[12];
    FDCAN_ProtocolStatusTypeDef ps;
    FDCAN_ErrorCountersTypeDef ec;

    Diag_Printf("STREFY :");
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf(" %s", fmt_t(tts.zones[z], tb));
    Diag_Printf("\r\nCAN    : ID 0x%03X [", tts.can_id);
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf("%u%s", tts.zone_bytes[z], z < TTS_ZONES - 1 ? " " : "");
    Diag_Printf("], tx ok %lu fail %lu\r\n", tts.can_tx_ok, tts.can_tx_fail);

    if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps) != HAL_OK ||
        HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec) != HAL_OK) {
        return;
    }
    const char *state = ps.BusOff ? "BUS-OFF" : ps.ErrorPassive ? "ERROR-PASSIVE"
                      : ps.Warning ? "WARNING" : "ERROR-ACTIVE (ok)";
    Diag_Printf("         stan %s, TEC %lu, REC %lu, ostatni blad %s, wolne TX FIFO %lu\r\n",
                state, ec.TxErrorCnt, ec.RxErrorCnt, lec_names[ps.LastErrorCode & 7],
                HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1));
    if (ps.LastErrorCode == FDCAN_PROTOCOL_ERROR_ACK) {
        Diag_Printf("         (ACK = nikt nie potwierdza ramek: brak innego wezla/terminacji?)\r\n");
    }
}

static void print_status(void)
{
    const uint32_t up = HAL_GetTick() / 1000;
    Diag_Printf("\r\n========== STAN PLYTKI  uptime %02lu:%02lu:%02lu ==========\r\n",
                up / 3600, up / 60 % 60, up % 60);
    status_mcu();
    status_sensor();
    status_can();
    Diag_Printf("PETLA  : cykl %lu, obliczenia %lu ms / okres %lu ms\r\n",
                tts.cycle_cnt, tts.cycle_ms, (unsigned long)TTS_PERIOD_MS);
    Diag_Printf("=== KONIEC RAPORTU ===\r\n");
}

/* ------------------------------------------------------------------ */
/* Self-test                                                           */
/* ------------------------------------------------------------------ */

static int check(int ok, const char *name)
{
    Diag_Printf("%s %s\r\n", ok ? "[ OK ]" : "[FAIL]", name);
    return !ok;
}

static void self_test(void)
{
    mlx_t *m = &tts.mlx;
    char a[12], b[12], c[12];
    int fails = 0;

    Diag_Printf("--- SELFTEST ---\r\n");
    fails += check(HAL_I2C_IsDeviceReady(&hi2c2, MLX_EEPROM_ADDR << 1, 3, 10) == HAL_OK, "I2C ACK 0x50 (MLX EEPROM)");
    fails += check(HAL_I2C_IsDeviceReady(&hi2c2, MLX_RAM_ADDR << 1, 3, 10) == HAL_OK, "I2C ACK 0x60 (MLX RAM)");

    mlx_status_t st = MLX_Init(m, &hi2c2);
    Diag_Printf("       init: %s  cfg=0x%04X trim=0x%02X res=%u-bit okres=%lums\r\n",
                MLX_StatusStr(st), m->cfg, m->trim & 0xFF, 15 + m->resolution, MLX_FramePeriodMs(m->cfg));
    fails += check(st == MLX_OK, "MLX init (EEPROM 2x zgodny, trim+cfg zweryfikowane)");
    fails += check(m->cfg & MLX_CFG_POR_FLAG, "MLX flaga POR ustawiona");

    st = MLX_ReadFrame(m);
    fails += check(st == MLX_OK, "MLX odczyt klatki (64px + PTAT + CP)");
    if (st == MLX_OK) st = MLX_Calculate(m);
    fails += check(st == MLX_OK && m->bad_pixels == 0, "MLX obliczenia: wszystkie 64 piksele w zakresie");

    Diag_Printf("       Ta=%s C  PTAT=%u  CP=%d\r\n", fmt_t(m->ta, a),
                m->frame[MLX_IDX_PTAT], (int16_t)m->frame[MLX_IDX_CP]);
    fails += check(m->ta >= -20.0f && m->ta <= 85.0f, "Ta w zakresie -20..85 C");

    pixel_stats_t s = pixel_stats(m->to);
    if (s.hottest >= 0) {
        Diag_Printf("       To min=%s max=%s srednia=%s C\r\n", fmt_t(s.min, a), fmt_t(s.max, b), fmt_t(s.avg, c));
    }
    if (st == MLX_OK) {
        float zones[TTS_ZONES];
        int all_valid = 1;
        Tts_ProcessZones(m->to, zones);
        for (int z = 0; z < TTS_ZONES; z++) all_valid &= !isnan(zones[z]);
        fails += check(all_valid, "8 stref policzonych");
    }

    if (fails == 0) Diag_Printf("SELFTEST: PASS\r\n");
    else Diag_Printf("SELFTEST: FAIL (%d)\r\n", fails);
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */

static void print_help(void)
{
    Diag_Printf("Komendy:\r\n"
                "  p  ping -> pong\r\n"
                "  i  info o MCU (banner)\r\n"
                "  s  skan I2C2\r\n"
                "  d  raport stanu plytki (VDD, temp. MCU, czujnik, I2C, CAN)\r\n"
                "  a  auto-raport stanu co 10 s wlacz/wylacz\r\n"
                "  t  self-test czujnika\r\n");
    Diag_Printf("  f  tabela 4x16 temperatur + strefy\r\n"
                "  x  zrzut maszynowy dla tools/tts_check.py\r\n"
                "  c  rejestry cfg/trim czujnika\r\n"
                "  r  ponowny init czujnika\r\n"
                "  q/n  heartbeat wylacz/wlacz\r\n"
                "  v/w  strumien klatek wlacz/wylacz\r\n");
}

static void print_registers(void)
{
    uint16_t cfg = 0, trim = 0;
    mlx_status_t cfg_st = MLX_ReadConfig(&tts.mlx, &cfg);
    mlx_status_t trim_st = MLX_ReadTrim(&tts.mlx, &trim);
    Diag_Printf("cfg=0x%04X (%s) trim=0x%04X (%s) POR=%u res=%u-bit RR=%lums\r\n",
                cfg, MLX_StatusStr(cfg_st), trim, MLX_StatusStr(trim_st),
                (cfg & MLX_CFG_POR_FLAG) ? 1 : 0, 15 + ((cfg >> 4) & 3), MLX_FramePeriodMs(cfg));
}

static void set_flag(int *flag, int value, const char *name)
{
    *flag = value;
    Diag_Printf("%s %s\r\n", name, value ? "ON" : "OFF");
}

static void handle_command(uint8_t c)
{
    switch (c) {
    case 'p': Diag_Printf("pong (uptime %lu ms)\r\n", HAL_GetTick()); break;
    case 'i': print_banner(); break;
    case 's': i2c_scan(); break;
    case 'd': print_status(); break;
    case 'a': set_flag(&status_auto, !status_auto, "auto-raport"); break;
    case 't': self_test(); break;
    case 'f': print_frame_table(); break;
    case 'x': print_export(); break;
    case 'c': print_registers(); break;
    case 'r': tts.mlx.ready = 0; Diag_Printf("re-init w nastepnym cyklu\r\n"); break;
    case 'q': set_flag(&heartbeat_on, 0, "heartbeat"); break;
    case 'n': set_flag(&heartbeat_on, 1, "heartbeat"); break;
    case 'v': set_flag(&stream_on, 1, "stream"); break;
    case 'w': set_flag(&stream_on, 0, "stream"); break;
    case 'h': case '?': print_help(); break;
    case '\r': case '\n': case ' ': break;
    default:
        Diag_Printf("? nieznana komenda '%c' (h=help)\r\n", (c >= 32 && c < 127) ? c : '.');
        break;
    }
}

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */

/* Called right after SystemClock_Config, before the other peripherals,
   so that a failing FDCAN/I2C init still produces output. */
void Diag_Init(void)
{
    reset_flags = RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    MX_USART5_UART_Init();
    print_banner();
}

void Diag_Boot(void)
{
    adc_init();
    Diag_Printf("[ OK ] Peripherals init (GPIO/FDCAN/I2C2/LPTIM1/TIM1/USART5)\r\n");
    i2c_scan();
    self_test();
    next_status = HAL_GetTick();
}

void Diag_AfterCycle(void)
{
    if (heartbeat_on) print_heartbeat();
    if (stream_on) print_stream();
    if (status_auto && (int32_t)(HAL_GetTick() - next_status) >= 0) {
        next_status = HAL_GetTick() + STATUS_PERIOD_MS;
        print_status();
    }
}

void Diag_Delay(uint32_t ms)
{
    const uint32_t start = HAL_GetTick();
    uint8_t c;
    do {
        if (uart_ready()) {
            rx_irq_enable();
            while (rx_get(&c)) handle_command(c);
        }
    } while (HAL_GetTick() - start < ms);
}
