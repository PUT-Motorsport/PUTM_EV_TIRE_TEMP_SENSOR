#include "tts_led.h"
#include "main.h"

#define LED_TEST_STEP_MS  250U

static const struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} leds[LED_COUNT] = {
    [LED_OK]      = { GPIOB, GPIO_PIN_8 },   /* D6 */
    [LED_CAN_OK]  = { GPIOB, GPIO_PIN_7 },   /* D4 */
    [LED_CAN_ERR] = { GPIOB, GPIO_PIN_6 },   /* D2 */
    [LED_ERR]     = { GPIOD, GPIO_PIN_3 },   /* D5 */
};

static uint32_t last_confirmed;
static int ok_phase;

/* Active low: BSRR upper half = reset (LED on), lower half = set (LED off).
   Works with interrupts disabled. */
void TtsLed_Set(tts_led_t led, int on)
{
    if ((unsigned)led >= LED_COUNT) return;
    leds[led].port->BSRR = on ? ((uint32_t)leds[led].pin << 16) : leds[led].pin;
}

void TtsLed_AllOff(void)
{
    for (int i = 0; i < LED_COUNT; i++) TtsLed_Set((tts_led_t)i, 0);
}

void TtsLed_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    TtsLed_AllOff();   /* set the output latch before switching to output mode */

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    for (int i = 0; i < LED_COUNT; i++) {
        gpio.Pin = leds[i].pin;
        HAL_GPIO_Init(leds[i].port, &gpio);
    }

    last_confirmed = 0;
    ok_phase = 0;
}

void TtsLed_Test(void)
{
    for (int i = 0; i < LED_COUNT; i++) {
        TtsLed_AllOff();
        TtsLed_Set((tts_led_t)i, 1);
        HAL_Delay(LED_TEST_STEP_MS);
    }
    for (int i = 0; i < LED_COUNT; i++) TtsLed_Set((tts_led_t)i, 1);
    HAL_Delay(2 * LED_TEST_STEP_MS);
    TtsLed_AllOff();
}

void TtsLed_Update(int sensor_ok)
{
    const tts_can_status_t *can = TtsCan_Status();

    ok_phase = sensor_ok ? !ok_phase : 0;
    TtsLed_Set(LED_OK, ok_phase);
    TtsLed_Set(LED_ERR, !sensor_ok);

    /* tx_confirmed is updated when the controller is serviced, i.e. a frame
       queued in the previous cycle shows up here. */
    const int acked = can->tx_confirmed != last_confirmed;
    last_confirmed = can->tx_confirmed;
    const int can_problem = can->bus_off || !can->last_ok ||
                            can->last_error != FDCAN_PROTOCOL_ERROR_NONE || !acked;

    TtsLed_Set(LED_CAN_OK, acked);
    TtsLed_Set(LED_CAN_ERR, can_problem);
}

void TtsLed_Fault(void)
{
    TtsLed_Set(LED_OK, 0);
    TtsLed_Set(LED_CAN_OK, 0);
    TtsLed_Set(LED_ERR, 1);
    TtsLed_Set(LED_CAN_ERR, 1);
}
