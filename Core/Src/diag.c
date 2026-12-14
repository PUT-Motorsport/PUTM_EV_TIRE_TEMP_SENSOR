/**
 * UART diagnostics of the Tire Temp Sensor.
 *
 * USART5 on PB0/PB1 (TX/RX swapped in usart.c), ST-Link VCP, 115200 8N1.
 * Reads application state from `tts` (main.h). Commands are single characters,
 * listed in the `commands` table at the bottom of this file.
 *
 * The output format is parsed by tools/tts_check.py - keep them in sync.
 */
#include "main.h"
#include "usart.h"
#include "i2c.h"
#include "fdcan.h"
#include "mcu_monitor.h"
#include "tts_led.h"
#include "tts_wdg.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AUTO_REPORT_PERIOD_MS  10000U
#define RX_BUF_SIZE            64U     /* power of two */
#define TEMP_TEXT_SIZE         12      /* buffer size for fmt_temp() */

#define ARRAY_SIZE(a)  (sizeof(a) / sizeof((a)[0]))

static uint32_t reset_flags;
static uint32_t next_auto_report;
static int heartbeat_enabled = 1;
static int stream_enabled = 0;
static int auto_report_enabled = 1;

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
    for (unsigned i = 0; i < ARRAY_SIZE(parts); i++) {
        for (const char *s = parts[i]; *s; s++) {
            for (uint32_t guard = 100000; !(USART5->ISR & USART_ISR_TXE_TXFNF) && guard; guard--) {}
            USART5->TDR = (uint8_t)*s;
        }
    }
}

/* "-12.3" - nano.specs printf has no float support. */
static const char *fmt_temp(float t, char *buf)
{
    if (isnan(t)) return strcpy(buf, "nan");
    if (isinf(t)) return strcpy(buf, t > 0 ? "+inf" : "-inf");
    if (t > 99999.0f) t = 99999.0f;
    if (t < -99999.0f) t = -99999.0f;
    int x = (int)lroundf(t * 10.0f);
    snprintf(buf, TEMP_TEXT_SIZE, "%s%u.%u", x < 0 ? "-" : "", (unsigned)abs(x) / 10 % 100000u, (unsigned)abs(x) % 10);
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
    for (unsigned i = 0; i < ARRAY_SIZE(causes); i++) {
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
    Diag_Printf("Kolo   : %s\r\n", TtsCan_WheelName());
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
    char text[TEMP_TEXT_SIZE];
    const tts_can_status_t *can = TtsCan_Status();

    Diag_Printf("#%lu t=%lu sens=%s Ta=%s bad=%u zones=", tts.cycle_cnt, HAL_GetTick(),
                MLX_StatusStr(tts.sensor_status), fmt_temp(tts.mlx.ta, text), tts.mlx.bad_pixels);
    for (int z = 0; z < TTS_ZONES; z++) {
        Diag_Printf("%s%s", fmt_temp(tts.zones[z], text), z < TTS_ZONES - 1 ? "," : "");
    }
    Diag_Printf(" CAN=%s(ok %lu fail %lu) cyc=%lums\r\n", can->last_ok ? "ok" : "FAIL",
                can->tx_ok, can->tx_fail, tts.cycle_ms);
}

static void print_frame_table(void)
{
    char text[TEMP_TEXT_SIZE];

    Diag_Printf("Ta=%s C, To [C] (wiersz x kolumna 0..15):\r\n", fmt_temp(tts.mlx.ta, text));
    for (int r = 0; r < MLX_ROWS; r++) {
        Diag_Printf("  r%d:", r);
        for (int c = 0; c < MLX_COLS; c++) Diag_Printf(" %5s", fmt_temp(tts.mlx.to[MLX_Index(r, c)], text));
        Diag_Printf("\r\n");
    }
    Diag_Printf("  zones:");
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf("  %5s  ", fmt_temp(tts.zones[z], text));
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
    for (int i = 0; i < MLX_EEPROM_SIZE; i++) Diag_Printf("%02X", m->ee[i]);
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
    char text[TEMP_TEXT_SIZE];

    if (McuMonitor_Read(&vdd, &temp)) {
        Diag_Printf("MCU    : VDD %lu.%02lu V %s, temp. MCU %s C, SYSCLK %lu MHz (HSI)\r\n",
                    vdd / 1000, vdd % 1000 / 10,
                    (vdd >= 3135 && vdd <= 3465) ? "[ok]" : "[POZA 3.3V +-5%]",
                    fmt_temp(temp, text), HAL_RCC_GetSysClockFreq() / 1000000);
    } else {
        Diag_Printf("MCU    : ADC nie odpowiada (brak pomiaru VDD/temp)\r\n");
    }
    print_reset_cause();
}

static void status_sensor(void)
{
    mlx_t *m = &tts.mlx;
    char min_text[TEMP_TEXT_SIZE], avg_text[TEMP_TEXT_SIZE], max_text[TEMP_TEXT_SIZE];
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
                fmt_temp(m->ta, avg_text), m->frame[MLX_IDX_PTAT], (int16_t)m->frame[MLX_IDX_CP], m->bad_pixels);

    pixel_stats_t s = pixel_stats(m->to);
    if (s.hottest >= 0) {
        Diag_Printf("         To min %s / sr %s / max %s C (max w r%d k%d)\r\n",
                    fmt_temp(s.min, min_text), fmt_temp(s.avg, avg_text), fmt_temp(s.max, max_text),
                    s.hottest % MLX_ROWS, s.hottest / MLX_ROWS);
    }
    Diag_Printf("I2C2   : bledy %lu, re-init czujnika %lu, ostatni kod bledu 0x%lX, klatki OK %lu\r\n",
                m->stats.i2c_errors, m->stats.reinits, m->stats.last_hal_error, m->stats.frames_ok);
}

/* Decoded from the registers, so it shows what the controller really does. */
static const char *can_mode_name(void)
{
    const uint32_t cccr = hfdcan1.Instance->CCCR;
    const int monitoring = (cccr & FDCAN_CCCR_MON) != 0;

    if ((cccr & FDCAN_CCCR_TEST) && (hfdcan1.Instance->TEST & FDCAN_TEST_LBCK)) {
        return monitoring ? "INTERNAL-LOOPBACK" : "EXTERNAL-LOOPBACK";
    }
    if (monitoring) return "BUS-MONITORING";
    return (cccr & FDCAN_CCCR_ASM) ? "RESTRICTED" : "NORMAL";
}

static void status_can(void)
{
    char text[TEMP_TEXT_SIZE];
    const tts_can_status_t *can = TtsCan_Status();
    FDCAN_ProtocolStatusTypeDef ps;
    FDCAN_ErrorCountersTypeDef ec;

    HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps);
    HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
    const char *state = ps.BusOff ? "BUS-OFF" : ps.ErrorPassive ? "ERROR-PASSIVE"
                      : ps.Warning ? "WARNING" : "ERROR-ACTIVE (ok)";

    Diag_Printf("STREFY :");
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf(" %s", fmt_temp(tts.zones[z], text));
    Diag_Printf("\r\nCAN    : ID 0x%03X (%s) [", can->id, TtsCan_WheelName());
    for (int z = 0; z < TTS_ZONES; z++) Diag_Printf("%u%s", tts.zone_bytes[z], z < TTS_ZONES - 1 ? " " : "");
    Diag_Printf("], tx ok %lu fail %lu\r\n", can->tx_ok, can->tx_fail);
    Diag_Printf("         stan %s, TEC %lu, REC %lu, ostatni blad %s, wolne TX FIFO %lu\r\n",
                state, ec.TxErrorCnt, ec.RxErrorCnt, TtsCan_ErrorName(can->last_error),
                HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1));
    Diag_Printf("         tryb %s\r\n", can_mode_name());
    Diag_Printf("         potwierdzone %lu, odebrane %lu, bus-off %lu\r\n",
                can->tx_confirmed, can->rx_count, can->bus_off_count);
    if (can->last_error == FDCAN_PROTOCOL_ERROR_ACK) {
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

/* Returns the number of failures (0 or 1), so results can be summed. */
static int check(int ok, const char *name)
{
    Diag_Printf("%s %s\r\n", ok ? "[ OK ]" : "[FAIL]", name);
    return !ok;
}

static void self_test(void)
{
    mlx_t *m = &tts.mlx;
    char min_text[TEMP_TEXT_SIZE], max_text[TEMP_TEXT_SIZE], avg_text[TEMP_TEXT_SIZE];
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

    Diag_Printf("       Ta=%s C  PTAT=%u  CP=%d\r\n", fmt_temp(m->ta, avg_text),
                m->frame[MLX_IDX_PTAT], (int16_t)m->frame[MLX_IDX_CP]);
    fails += check(m->ta >= -20.0f && m->ta <= 85.0f, "Ta w zakresie -20..85 C");

    pixel_stats_t s = pixel_stats(m->to);
    if (s.hottest >= 0) {
        Diag_Printf("       To min=%s max=%s srednia=%s C\r\n",
                    fmt_temp(s.min, min_text), fmt_temp(s.max, max_text), fmt_temp(s.avg, avg_text));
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

static void set_flag(int *flag, int value, const char *name)
{
    *flag = value;
    Diag_Printf("%s %s\r\n", name, value ? "ON" : "OFF");
}

static void cmd_ping(void)          { Diag_Printf("pong (uptime %lu ms)\r\n", HAL_GetTick()); }
static void cmd_auto_report(void)   { set_flag(&auto_report_enabled, !auto_report_enabled, "auto-raport"); }
static void cmd_heartbeat_off(void) { set_flag(&heartbeat_enabled, 0, "heartbeat"); }
static void cmd_heartbeat_on(void)  { set_flag(&heartbeat_enabled, 1, "heartbeat"); }
static void cmd_stream_on(void)     { set_flag(&stream_enabled, 1, "stream"); }
static void cmd_stream_off(void)    { set_flag(&stream_enabled, 0, "stream"); }

static void cmd_registers(void)
{
    uint16_t cfg = 0, trim = 0;
    mlx_status_t cfg_st = MLX_ReadConfig(&tts.mlx, &cfg);
    mlx_status_t trim_st = MLX_ReadTrim(&tts.mlx, &trim);
    Diag_Printf("cfg=0x%04X (%s) trim=0x%04X (%s) POR=%u res=%u-bit RR=%lums\r\n",
                cfg, MLX_StatusStr(cfg_st), trim, MLX_StatusStr(trim_st),
                (cfg & MLX_CFG_POR_FLAG) ? 1 : 0, 15 + ((cfg >> 4) & 3), MLX_FramePeriodMs(cfg));
}

static void cmd_reinit(void)
{
    tts.mlx.ready = 0;
    Diag_Printf("re-init w nastepnym cyklu\r\n");
}

static void cmd_led_test(void)
{
    Diag_Printf("LED test od gory: D6 OK -> D4 CAN OK -> D2 CAN ERR -> D5 ERR czujnika -> wszystkie\r\n");
    TtsLed_Test();
    Diag_Printf("LED test: koniec\r\n");
}

/* Hangs on purpose without refreshing the IWDG: the board must reset
   after ~TTS_WDG_TIMEOUT_MS. Interrupts stay on, so the tick keeps counting. */
static void cmd_wdg_test(void)
{
    Diag_Printf("WDG test: petla bez odswiezania watchdoga, reset za ~%lu ms\r\n",
                (unsigned long)TTS_WDG_TIMEOUT_MS);
    const uint32_t start = HAL_GetTick();
    uint32_t next_print = start;
    for (;;) {
        if ((int32_t)(HAL_GetTick() - next_print) >= 0) {
            Diag_Printf("WDG test: %lu ms\r\n", (unsigned long)(HAL_GetTick() - start));
            next_print += 500U;
        }
    }
}

static void cmd_help(void);

static const struct {
    char key;
    const char *help;
    void (*run)(void);
} commands[] = {
    { 'h', "lista komend",                                 cmd_help },
    { 'p', "ping -> pong",                                 cmd_ping },
    { 'i', "info o MCU (banner)",                          print_banner },
    { 's', "skan I2C2",                                    i2c_scan },
    { 'd', "raport stanu plytki (VDD, MCU, czujnik, CAN)", print_status },
    { 'a', "auto-raport stanu co 10 s wlacz/wylacz",       cmd_auto_report },
    { 't', "self-test czujnika",                           self_test },
    { 'f', "tabela 4x16 temperatur + strefy",              print_frame_table },
    { 'x', "zrzut maszynowy dla tools/tts_check.py",       print_export },
    { 'c', "rejestry cfg/trim czujnika",                   cmd_registers },
    { 'r', "ponowny init czujnika",                        cmd_reinit },
    { 'q', "heartbeat wylacz",                             cmd_heartbeat_off },
    { 'n', "heartbeat wlacz",                              cmd_heartbeat_on },
    { 'v', "strumien klatek wlacz",                        cmd_stream_on },
    { 'w', "strumien klatek wylacz",                       cmd_stream_off },
    { 'l', "test diod LED (~1.5 s)",                       cmd_led_test },
    { '!', "test watchdoga: zawiesza plytke, reset po ~4 s", cmd_wdg_test },
};

static void cmd_help(void)
{
    Diag_Printf("Komendy:\r\n");
    for (unsigned i = 0; i < ARRAY_SIZE(commands); i++) {
        Diag_Printf("  %c  %s\r\n", commands[i].key, commands[i].help);
    }
}

static void handle_command(uint8_t c)
{
    if (c == '\r' || c == '\n' || c == ' ') return;
    if (c == '?') c = 'h';

    for (unsigned i = 0; i < ARRAY_SIZE(commands); i++) {
        if (commands[i].key == c) {
            commands[i].run();
            return;
        }
    }
    Diag_Printf("? nieznana komenda '%c' (h=help)\r\n", (c >= 32 && c < 127) ? c : '.');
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
    McuMonitor_Init();
    Diag_Printf("[ OK ] Peripherals init (GPIO/FDCAN/I2C2/LPTIM1/TIM1/USART5)\r\n");
    if (reset_flags & RCC_CSR_IWDGRSTF) {
        Diag_Printf("[WARN] poprzedni reset wykonal watchdog (petla stanela na > %lu ms)\r\n",
                    (unsigned long)TTS_WDG_TIMEOUT_MS);
    }
    i2c_scan();
    TtsWdg_Kick();
    self_test();
    next_auto_report = HAL_GetTick();
}

void Diag_AfterCycle(void)
{
    if (heartbeat_enabled) print_heartbeat();
    if (stream_enabled) print_stream();
    if (auto_report_enabled && (int32_t)(HAL_GetTick() - next_auto_report) >= 0) {
        next_auto_report = HAL_GetTick() + AUTO_REPORT_PERIOD_MS;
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
            /* Kick before and after: some commands block for ~1.5 s
               (t, r, l), so a long one does not trip the IWDG. */
            while (rx_get(&c)) {
                TtsWdg_Kick();
                handle_command(c);
                TtsWdg_Kick();
            }
        }
    } while (HAL_GetTick() - start < ms);
}
