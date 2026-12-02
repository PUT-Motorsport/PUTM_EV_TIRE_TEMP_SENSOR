#include "tts_can.h"
#include "main.h"
#include "fdcan.h"

#include "can_driver.hpp"
#include "generated/PUTM_CAN_M.h"

#include <algorithm>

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
    const PUTM_CAN_M_tire_temp_rr_t msg = {
        .tire_temp_rr_1 = zone_bytes[0],
        .tire_temp_rr_2 = zone_bytes[1],
        .tire_temp_rr_3 = zone_bytes[2],
        .tire_temp_rr_4 = zone_bytes[3],
        .tire_temp_rr_5 = zone_bytes[4],
        .tire_temp_rr_6 = zone_bytes[5],
        .tire_temp_rr_7 = zone_bytes[6],
        .tire_temp_rr_8 = zone_bytes[7],
    };
    return can_m.Send(status.id, msg);
}

} // namespace

extern "C" {

int TtsCan_Init(void)
{
    status.id = PUTM_CAN_M_TIRE_TEMP_RR_FRAME_ID;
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

const char *TtsCan_ErrorName(uint8_t error)
{
    static const char *const names[] = { "brak", "STUFF", "FORM", "ACK", "BIT1", "BIT0", "CRC" };
    return (error < sizeof(names) / sizeof(names[0])) ? names[error] : "?";
}

} // extern "C"
