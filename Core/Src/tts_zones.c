#include "tts_zones.h"
#include "mlx90621.h"

#include <math.h>

#define ZONE_COLD_REJECT_C   10.0f   /* drop pixels colder than zone median - 10 C */

static void sort_floats(float *a, int n)
{
    for (int i = 1; i < n; i++) {
        float v = a[i];
        int j = i - 1;
        for (; j >= 0 && a[j] > v; j--) a[j + 1] = a[j];
        a[j + 1] = v;
    }
}

static float median_sorted(const float *a, int n)
{
    if (n <= 0) return NAN;
    return (n % 2) ? a[n / 2] : 0.5f * (a[n / 2 - 1] + a[n / 2]);
}

/* Median, drop pixels much colder than it (background / tyre edge), median
   again. NaN pixels are skipped. */
void Tts_ProcessZones(const float *to, float *zones)
{
    for (int z = 0; z < TTS_ZONES; z++) {
        float px[2 * MLX_ROWS];
        int n = 0;
        for (int col = 2 * z; col < 2 * z + 2; col++) {
            for (int row = 0; row < MLX_ROWS; row++) {
                float t = to[MLX_Index(row, col)];
                if (!isnan(t)) px[n++] = t;
            }
        }
        sort_floats(px, n);
        const float limit = median_sorted(px, n) - ZONE_COLD_REJECT_C;

        int first_warm = 0;
        while (first_warm < n && px[first_warm] < limit) first_warm++;
        zones[z] = median_sorted(px + first_warm, n - first_warm);
    }
}

uint8_t Tts_ZoneToCanByte(float t)
{
    if (isnan(t)) return TTS_ZONE_BYTE_INVALID;
    if (t <= 0.0f) return 0;
    if (t >= (float)TTS_ZONE_BYTE_MAX) return TTS_ZONE_BYTE_MAX;
    return (uint8_t)(t + 0.5f);
}
