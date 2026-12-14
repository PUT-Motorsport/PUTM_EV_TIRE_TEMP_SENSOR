/**
 * CAN link of the sensor: transceiver control, sending the zone frame and
 * automatic recovery from bus-off. Call from thread context only.
 */
#ifndef TTS_CAN_H
#define TTS_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct {
    uint16_t id;              /* frame ID */
    uint8_t  last_ok;         /* last frame was accepted into the TX FIFO */
    uint8_t  bus_off;         /* controller is off the bus */
    uint8_t  last_error;      /* FDCAN_PROTOCOL_ERROR_*, kept until a frame gets through */
    uint32_t tx_ok;           /* frames accepted into the TX FIFO */
    uint32_t tx_fail;         /* frames rejected (FIFO full or bus-off) */
    uint32_t tx_confirmed;    /* frames really sent and acknowledged on the bus */
    uint32_t bus_off_count;   /* bus-off events */
    uint32_t rx_count;        /* frames received from other nodes */
} tts_can_status_t;

/* Sets the transceiver to normal mode and starts the controller. Returns 0 on failure. */
int TtsCan_Init(void);

/* One call per measurement cycle: services recovery, then queues the frame. */
void TtsCan_SendZones(const uint8_t *zone_bytes);

/* Current state, freshly read from the controller. */
const tts_can_status_t *TtsCan_Status(void);

const char *TtsCan_ErrorName(uint8_t error);

/* "FL", "FR", "RL" or "RR", chosen at build time (CMake option TTS_WHEEL). */
const char *TtsCan_WheelName(void);

#ifdef __cplusplus
}
#endif

#endif /* TTS_CAN_H */
