/**
 * MCU supply voltage and die temperature, measured with the internal ADC.
 */
#ifndef MCU_MONITOR_H
#define MCU_MONITOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void McuMonitor_Init(void);

/* Returns 0 if the ADC does not respond. */
int McuMonitor_Read(uint32_t *vdd_mv, float *temp_c);

#ifdef __cplusplus
}
#endif

#endif /* MCU_MONITOR_H */
