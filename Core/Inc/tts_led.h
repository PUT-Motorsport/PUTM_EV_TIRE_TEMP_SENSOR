#ifndef TTS_LED_H
#define TTS_LED_H

#ifdef __cplusplus
extern "C" {
#endif

/* Status LEDs of PCB v3.0 (sheet LEDs.kicad_sch). Every LED has its anode on
   +3V3 through 1k5, so it lights when the MCU pin is driven LOW.

   Listed in the order they sit on the board, top to bottom. The functions
   are assigned by position, not by the net name on the schematic. LED colours
   differ between boards, so they are not part of the meaning.

   | LED                     | Pin | Meaning in this firmware                   |
   |-------------------------|-----|--------------------------------------------|
   | D6  ADRESS_INDICATOR_2  | PB8 | blinks (toggles every cycle): loop alive, sensor OK |
   | D4  ADRESS_INDICATOR_1  | PB7 | on: last CAN frame acknowledged on the bus |
   | D2  LED_ERR             | PB6 | on: CAN problem (no ACK, error, bus-off)   |
   | D5  LED_OK              | PD3 | on: sensor error (I2C, POR, RANGE...)      |
*/

/* Enum order = physical order, top to bottom; TtsLed_Test() walks it. */
typedef enum {
    LED_OK = 0,    /* D6, PB8 */
    LED_CAN_OK,    /* D4, PB7 */
    LED_CAN_ERR,   /* D2, PB6 */
    LED_ERR,       /* D5, PD3 */
    LED_COUNT
} tts_led_t;

/* Configures the pins (PD3 is not in CubeMX) and turns every LED off. */
void TtsLed_Init(void);

void TtsLed_Set(tts_led_t led, int on);
void TtsLed_AllOff(void);

/* Lights the LEDs one by one, then all together, then turns them off.
   Blocking, about 1.5 s. */
void TtsLed_Test(void);

/* Called once per measurement cycle, after the CAN frame was queued. */
void TtsLed_Update(int sensor_ok);

/* Error_Handler / HardFault: LED_ERR (D5) and LED_CAN_ERR (D2) on, the other two off.
   Register access only. */
void TtsLed_Fault(void);

#ifdef __cplusplus
}
#endif

#endif /* TTS_LED_H */
