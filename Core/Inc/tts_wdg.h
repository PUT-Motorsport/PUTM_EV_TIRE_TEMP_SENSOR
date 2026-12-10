#ifndef TTS_WDG_H
#define TTS_WDG_H

#ifdef __cplusplus
extern "C" {
#endif

/* Independent watchdog (IWDG), clocked from LSI (~32 kHz, own oscillator).
   If the firmware stops calling TtsWdg_Kick() for about TTS_WDG_TIMEOUT_MS,
   the MCU resets itself. The next boot banner then shows "Reset : IWDG".

   Configured with registers, not through CubeMX: do not also enable IWDG
   in the .ioc. Once started, the IWDG cannot be stopped until reset.
   It is frozen while the core is halted by the debugger. */

/* Nominal timeout. LSI on the G0 is 29.5..34 kHz, so the real timeout
   is about 3.8..4.3 s. The longest legal gap between kicks is about 2.6 s
   (sensor re-init ~1.1 s + rest of the cycle + wait to the next 1 s slot). */
#define TTS_WDG_TIMEOUT_MS  4000U

void TtsWdg_Start(void);
void TtsWdg_Kick(void);

#ifdef __cplusplus
}
#endif

#endif /* TTS_WDG_H */
