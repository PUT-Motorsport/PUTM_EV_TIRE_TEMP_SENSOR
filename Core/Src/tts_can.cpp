#include "tts_can.h"
#include "main.h"
#include "fdcan.h"

#include "can_driver.hpp"
#include "generated/PUTM_CAN_M.h"

#include <algorithm>

/* Wheel this board is built for: CMake option TTS_WHEEL = FL, FR, RL or RR
   (default RR), passed as TTS_WHEEL_<wheel>. Selects the CAN ID and message type. */
#if defined(TTS_WHEEL_FL)
#define TTS_WHEEL_NAME     "FL"
#define TTS_WHEEL_ID       PUTM_CAN_M_TIRE_TEMP_FL_FRAME_ID
#define TTS_WHEEL_MSG      PUTM_CAN_M_tire_temp_fl_t
#define TTS_WHEEL_FIELD(n) tire_temp_fl_##n
#elif defined(TTS_WHEEL_FR)
#define TTS_WHEEL_NAME     "FR"
#define TTS_WHEEL_ID       PUTM_CAN_M_TIRE_TEMP_FR_FRAME_ID
#define TTS_WHEEL_MSG      PUTM_CAN_M_tire_temp_fr_t
#define TTS_WHEEL_FIELD(n) tire_temp_fr_##n
#elif defined(TTS_WHEEL_RL)
#define TTS_WHEEL_NAME     "RL"
#define TTS_WHEEL_ID       PUTM_CAN_M_TIRE_TEMP_RL_FRAME_ID
#define TTS_WHEEL_MSG      PUTM_CAN_M_tire_temp_rl_t
#define TTS_WHEEL_FIELD(n) tire_temp_rl_##n
#elif defined(TTS_WHEEL_RR)
#define TTS_WHEEL_NAME     "RR"
#define TTS_WHEEL_ID       PUTM_CAN_M_TIRE_TEMP_RR_FRAME_ID
#define TTS_WHEEL_MSG      PUTM_CAN_M_tire_temp_rr_t
#define TTS_WHEEL_FIELD(n) tire_temp_rr_##n
#else
#error "Wheel not selected: configure CMake with -DTTS_WHEEL=FL|FR|RL|RR"
#endif

namespace {

/* ADM3057E STBY on PD0: low = normal mode, high = standby. */
GPIO_TypeDef *const kStbyPort = GPIOD;
constexpr uint16_t kStbyPin = GPIO_PIN_0;
constexpr uint32_t kTransceiverWakeMs = 1;

/* Restart attempts back off so a faulty transceiver cannot keep disturbing a
   live bus with error frames. */
constexpr uint32_t kRestartDelayMinMs = 1000;
constexpr uint32_t kRestartDelayMaxMs = 8000;

putm_ev_can::CanDriver can_m;   /* instance name required by the CAN library docs */
tts_can_status_t status;

uint32_t pending_buffers;     /* TX buffers queued and not yet seen as sent */
uint32_t restart_delay_ms = kRestartDelayMinMs;
uint32_t restart_at;
bool restart_pending;

void enable_transceiver()
{
    __HAL_RCC_GPIOD_CLK_ENABLE();
    HAL_GPIO_WritePin(kStbyPort, kStbyPin, GPIO_PIN_RESET);

    GPIO_InitTypeDef gpio = {};
    gpio.Pin = kStbyPin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(kStbyPort, &gpio);

    HAL_Delay(kTransceiverWakeMs);
}

/* A request leaves TXBRP when its transmission ends. Without automatic
   retransmission that also happens after a failed attempt, so only buffers
   with "transmission occurred" (TXBTO) set count as sent. */
void count_sent_frames()
{
    const uint32_t finished = pending_buffers & ~hfdcan1.Instance->TXBRP;
    if (finished == 0) return;

    pending_buffers &= ~finished;
    const uint32_t sent = finished & hfdcan1.Instance->TXBTO;
    if (sent == 0) return;

    status.tx_confirmed += __builtin_popcount(sent);
    status.last_error = FDCAN_PROTOCOL_ERROR_NONE;
    restart_delay_ms = kRestartDelayMinMs;
}

/* Reading the protocol status clears the error code in hardware, so it has to
   be remembered here. */
void refresh_status()
{
    count_sent_frames();

    FDCAN_ProtocolStatusTypeDef ps;
    HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps);
    if (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE && ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
        status.last_error = (uint8_t)ps.LastErrorCode;
    }
    status.bus_off = ps.BusOff ? 1 : 0;
    status.rx_count = can_m.GetDiagnostics().rx_count;
}

/* Stop also empties the TX FIFO, so stale readings are not sent later. */
bool restart_controller()
{
    pending_buffers = 0;
    return HAL_FDCAN_Stop(&hfdcan1) == HAL_OK && HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}

void recover_from_bus_off()
{
    if (!status.bus_off) {
        restart_pending = false;
        return;
    }

    const uint32_t now = HAL_GetTick();

    if (!restart_pending) {
        restart_pending = true;
        restart_at = now + restart_delay_ms;
        status.bus_off_count++;
        Diag_Printf("[WARN] CAN BUS-OFF #%lu, ostatni blad %s, restart za %lu ms\r\n",
                    (unsigned long)status.bus_off_count, TtsCan_ErrorName(status.last_error),
                    (unsigned long)restart_delay_ms);
        return;
    }

    if ((int32_t)(now - restart_at) < 0) return;

    restart_delay_ms = std::min(restart_delay_ms * 2, kRestartDelayMaxMs);
    if (restart_controller()) {
        restart_pending = false;
        status.bus_off = 0;
        Diag_Printf("[INFO] CAN restart\r\n");
    } else {
        restart_at = now + restart_delay_ms;
        Diag_Printf("[FAIL] CAN restart, HAL error 0x%lX\r\n", (unsigned long)hfdcan1.ErrorCode);
    }
}

bool send_frame(const uint8_t *zone_bytes)
{
    const TTS_WHEEL_MSG msg = {
        .TTS_WHEEL_FIELD(1) = zone_bytes[0],
        .TTS_WHEEL_FIELD(2) = zone_bytes[1],
        .TTS_WHEEL_FIELD(3) = zone_bytes[2],
        .TTS_WHEEL_FIELD(4) = zone_bytes[3],
        .TTS_WHEEL_FIELD(5) = zone_bytes[4],
        .TTS_WHEEL_FIELD(6) = zone_bytes[5],
        .TTS_WHEEL_FIELD(7) = zone_bytes[6],
        .TTS_WHEEL_FIELD(8) = zone_bytes[7],
    };
    return can_m.Send(status.id, msg);
}

} // namespace

extern "C" {

int TtsCan_Init(void)
{
    status.id = TTS_WHEEL_ID;
    enable_transceiver();
    return can_m.Init(&hfdcan1) ? 1 : 0;
}

void TtsCan_SendZones(const uint8_t *zone_bytes)
{
    refresh_status();
    recover_from_bus_off();

    status.last_ok = (!status.bus_off && send_frame(zone_bytes)) ? 1 : 0;
    if (status.last_ok) {
        status.tx_ok++;
        pending_buffers |= HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    } else {
        status.tx_fail++;
    }
}

const tts_can_status_t *TtsCan_Status(void)
{
    refresh_status();
    return &status;
}

const char *TtsCan_WheelName(void)
{
    return TTS_WHEEL_NAME;
}

const char *TtsCan_ErrorName(uint8_t error)
{
    static const char *const names[] = { "brak", "STUFF", "FORM", "ACK", "BIT1", "BIT0", "CRC" };
    return (error < sizeof(names) / sizeof(names[0])) ? names[error] : "?";
}

} // extern "C"
