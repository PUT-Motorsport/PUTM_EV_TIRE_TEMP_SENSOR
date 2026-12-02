/**
 * Tyre zones: 16x4 sensor pixels -> 8 zone temperatures -> CAN payload bytes.
 * Pure computation, no peripherals.
 */
#ifndef TTS_ZONES_H
#define TTS_ZONES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define TTS_ZONES               8
#define TTS_ZONE_BYTE_MAX       254U   /* highest temperature a CAN byte can carry, C */
#define TTS_ZONE_BYTE_INVALID   255U   /* no valid measurement */

/* 16 columns -> 8 zones of 2 columns x 4 rows. A zone with no valid pixel is NaN. */
void Tts_ProcessZones(const float *to, float *zones);

/* 0..254 C, rounded and clamped; NaN -> TTS_ZONE_BYTE_INVALID. */
uint8_t Tts_ZoneToCanByte(float t);

#ifdef __cplusplus
}
#endif

#endif /* TTS_ZONES_H */
