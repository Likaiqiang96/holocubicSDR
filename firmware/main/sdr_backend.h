/* Local (no-wire) access to the ESP32 RF capture backend used by the
 * HoloCubic on-device spectrum/waterfall application. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Capture `n` IQ samples at dump clock: 0 = 16 MS/s, 1 = 80 MS/s, 2 = 40 MS/s.
 * Data lives in the reserved dump region and is valid until the next capture. */
bool sdr_capture_raw(unsigned n, unsigned clock, unsigned *elapsed_us);
const uint32_t *sdr_samples(void);
/* Retune the receiver to an absolute center frequency in MHz. */
void sdr_set_frequency(unsigned mhz);
/* Gain control: -1 selects the hardware AGC, 0..sdr_gain_max() forces a
 * manual RF gain code. Returns false when the code is out of range. */
bool sdr_set_gain(int gain);
int sdr_gain_max(void);
bool sdr_gain_is_agc(void);
int sdr_gain_get(void);
