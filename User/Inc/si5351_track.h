#ifndef __SI5351_TRACK_H__
#define __SI5351_TRACK_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Frequency-tracking sweep configuration and per-channel resonance results. */
typedef struct {
  uint32_t f_min_hz;      /* Default 2,000,000 Hz */
  uint32_t f_max_hz;      /* Default 3,000,000 Hz */
  uint32_t step_hz;       /* Default 10,000 Hz (10 kHz) */
  uint32_t offset_hz;     /* Work freq = clamp(f_peak + offset_hz, f_min, f_max) */
  uint16_t settle_ms;     /* Settle time after frequency change (ms) */
  uint16_t samples;       /* Distinct ADC conversions averaged per step */
} si5351_track_cfg_t;

typedef struct {
  uint8_t  ch;            /* 0/1/2 */
  uint32_t f_peak;        /* Peak resonant frequency found during sweep */
  uint32_t f_work;        /* Applied working frequency = f_peak + offset (clamped) */
  uint16_t a_peak;        /* Averaged ADC reading at f_peak */
} si5351_track_state_t;

#ifdef __cplusplus
}
#endif

#endif /* __SI5351_TRACK_H__ */
