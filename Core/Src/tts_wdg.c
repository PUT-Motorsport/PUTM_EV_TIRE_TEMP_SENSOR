#include "tts_wdg.h"
#include "main.h"

#define IWDG_KEY_RELOAD   0xAAAAU
#define IWDG_KEY_ENABLE   0xCCCCU
#define IWDG_KEY_ACCESS   0x5555U

#define IWDG_PR_DIV64     4U        /* 32 kHz / 64 = 500 Hz, 2 ms per tick */
#define IWDG_TICK_HZ      (32000U / 64U)
#define IWDG_RELOAD       (TTS_WDG_TIMEOUT_MS * IWDG_TICK_HZ / 1000U)

_Static_assert(IWDG_RELOAD >= 1U && IWDG_RELOAD <= 0xFFFU, "IWDG reload out of range");

void TtsWdg_Start(void)
{
    /* Stop the watchdog while the debugger halts the core. */
    RCC->APBENR1 |= RCC_APBENR1_DBGEN;
    DBG->APBFZ1 |= DBG_APB_FZ1_DBG_IWDG_STOP;

    IWDG->KR = IWDG_KEY_ENABLE;      /* starts LSI and the counter */
    IWDG->KR = IWDG_KEY_ACCESS;      /* unlock PR / RLR */
    IWDG->PR = IWDG_PR_DIV64;
    IWDG->RLR = IWDG_RELOAD - 1U;

    /* Wait until the new values reach the LSI domain (a few LSI cycles).
       The guard only keeps a stuck update from hanging the boot. */
    for (uint32_t guard = 1000000U; (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)) && guard; guard--) {}

    IWDG->KR = IWDG_KEY_RELOAD;
}

void TtsWdg_Kick(void)
{
    IWDG->KR = IWDG_KEY_RELOAD;
}
