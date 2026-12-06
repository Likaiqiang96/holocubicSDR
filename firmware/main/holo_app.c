/* HoloCubic on-device SDR: capture 2.4 GHz IQ, run an on-chip FFT and render a
 * spectrum curve plus a scrolling waterfall on the ST7789 panel.
 *
 * Layout (240x240):
 *   y   0..21    status bar (frequency / rate / fps + peak readout)
 *   y  22..111   spectrum (90 px, floor-relative dB scale)
 *   y 112..239   waterfall (128 px)
 *
 * Reuses the esp-sdr spectrum math (Hann window, Q15 radix-2 FFT, 20log10
 * power code) and the shared spectrum workspace to keep static SRAM small.
 *
 * A small line console runs on UART0 (the CP2102 port) so the bridge can
 * retune the receiver and read quantitative numbers:
 *   f <mhz> | f up/dn [step] | r <16|40|80> | g hw|<0..max> | d <db>
 *   m | i | h
 */
#include "holo_app.h"

#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "dsps_fft2r.h"
#include "driver/uart.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "holo_display.h"
#include "sdr_backend.h"
#include "spectrum.h"
#include "spectrum_dc.h"
#include "spectrum_fft.h"
#include "spectrum_math.h"

#define W 240
#define STATUS_H 22
#define SPEC_Y 22
#define SPEC_H 90
#define WF_Y 112
#define WF_H 128
#define FFT_N 2048
/* Power-average this many captures per displayed frame: uncorrelated noise
 * drops by ~10*log10(n) dB, which makes both traces far easier to read. */
#define AVG_CAPTURES 3
/* ADC clip threshold for the 10-bit IQ samples (signed -512..511). */
#define CLIP_LEVEL 500
/* Manual RF gain used at boot: enough sensitivity for weak traffic while
 * leaving ~16 dB of headroom for nearby access points. Raise it with the
 * console (`g <n>`) if the CLP warning stays off, lower it if it appears. */
#define DEFAULT_GAIN 56
/* Default noise floor sits this many dB below the bottom of the colour ramp. */
#define FLOOR_MARGIN_DB 4
#define DEFAULT_DB_RANGE 45

static uint8_t s_wf[WF_H][W];           /* waterfall ring, 8-bit colour codes */
static uint16_t s_status[STATUS_H * W]; /* status bar canvas */
static uint16_t s_hist[256];
static uint16_t s_line[W];
static uint16_t s_batch[8 * W]; /* 8-row SPI batch to cut transaction overhead */
static uint8_t s_col[W];
static uint8_t s_hold[W];              /* peak-hold trace, normalised 0..255 */
static uint8_t s_hold_px[W];           /* hold height in spectrum pixels */
static int s_bin0[W + 1];              /* signed FFT bin index at each column */

static uint32_t s_accum[FFT_N]; /* power accumulator for AVG_CAPTURES frames */

static int s_wf_head;
static int16_t *s_fft;
static int16_t *s_window;
static uint8_t *s_codes; /* bin-ordered power codes, FFT_N entries */

/* Tunables changed at runtime by the console. */
static unsigned s_center_mhz = 2440;
static unsigned s_clock = 1; /* dump clock: 0 = 16, 1 = 80, 2 = 40 MS/s */
static unsigned s_rate_hz = 40000000u;
static unsigned s_view_hz = 60000000u; /* displayed span, <= sample rate */
static int s_db_range = DEFAULT_DB_RANGE;
static bool s_hold_on;
static bool s_freeze; /* pause acquisition so a photo shows one coherent frame */
static bool s_clipped; /* last frame touched the ADC rails */
static int s_gain_ceiling = 56; /* gain to return to after an automatic back-off */
static bool s_clip_heavy; /* many rail samples -> bigger gain step */
static int s_clip_run;
static int64_t s_last_backoff_us;
static int64_t s_last_clip_us;
static bool s_clip_recent; /* a frame was dropped recently */

/* Per-frame measurement results. */
static int s_floor_db;      /* per-frame reference level (10th percentile) */
static int s_min_db, s_max_db; /* raw column min/max, for diagnostics */
static int s_peak_db;       /* peak excess above the local noise baseline */
static int s_peak_col;      /* column of the peak */
static int s_peak_khz;      /* absolute peak frequency, kHz */
static uint8_t s_base[W];   /* per-column noise baseline, dB codes */
static bool s_base_valid;
static unsigned s_frame_no;
static int s_settle;        /* frames to skip after a retune/gain change */
/* ------------------------------------------------------- Bluetooth mode ---
 * Classic BR/EDR hops 1600 times per second over 79 x 1 MHz channels, far
 * faster than this display can sample. What the device *can* do is run the
 * capture loop without drawing, detect bursts above the noise floor and plot
 * the recent time/frequency hits in the bottom third of the screen: BLE
 * advertising and connection events (>= 7.5 ms apart) show up as individual
 * dots, classic traffic shows up as a uniform spread across all channels.
 *
 * The normal spectrum and a shorter waterfall stay on top, so the mode is
 * self-contained: no PC, no IMU. */
#define BT_CENTER_MHZ   2440
#define BT_CLOCK        1    /* 80 MS/s -> 80 MHz span covers 2400..2480 */
#define BT_GAIN         60   /* 80 MS/s: keep noise above the LSB floor */
#define BT_CHANNELS     79   /* 2402..2480 MHz, 1 MHz per channel */
#define BT_BASE_KHZ     2402000
/* A single-bin max over 2048 noise bins sits ~21 dB above the median by
 * chance, so the detector threshold has to be well above that. */
#define BT_THRESHOLD_DB 12
#define BT_BAR_Y        200                    /* bottom 1/6 of the screen */
#define BT_BAR_H        (HOLO_LCD_H - BT_BAR_Y) /* 40 px channel bars */
#define BT_BAR_MAX      BT_BAR_H               /* full-height bar == fresh hit */
#define BT_WF_H         88
#define BT_DRAW_US      45000

static int s_bt_threshold = BT_THRESHOLD_DB;
static uint32_t s_bt_k_q8 = 4058; /* 10^(threshold/10) * 256 */
static uint32_t s_bt_disp[FFT_N]; /* power sum for the display path */
static int s_bt_disp_n;
static unsigned s_bt_clipped;
static int s_bt_clip_run;
static bool s_bt_mode;
static uint8_t s_bt_occ[BT_CHANNELS];
static unsigned s_bt_frames, s_bt_frames_win;
static unsigned s_bt_hits, s_bt_hits_win;
static unsigned s_bt_fps, s_bt_hps;
static unsigned s_bt_ch_min = 99, s_bt_ch_max = 0, s_bt_ch_sum;
static int s_bt_last_ch = -1;
static int64_t s_bt_draw_us, s_bt_log_us;
static unsigned s_save_mhz = 2440, s_save_clock = 1;
static int s_save_gain = 56;

static void apply_rate(void);
static void bt_draw(void);
static void gain_backoff(void);
static void gain_backoff_steps(int db);
static void gain_recover(int64_t now);


/* ------------------------------------------------------------------ colours */

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

/* Classic jet palette: dark blue -> blue -> cyan -> green -> yellow -> red. */
static uint16_t jet(uint8_t v) {
    int r = 0, g = 0, b = 0;
    if (v < 32) {
        b = 72 + v * 5; /* floor is dark blue, never pure black */
    } else if (v < 96) {
        g = (v - 32) * 4;
        b = 255;
    } else if (v < 160) {
        g = 255;
        b = 255 - (v - 96) * 4;
    } else if (v < 224) {
        r = (v - 160) * 4;
        g = 255;
    } else {
        r = 255;
        g = 255 - (v - 224) * 4;
    }
    if (r > 255) r = 255;
    if (g > 255) g = 255;
    if (b > 255) b = 255;
    return rgb565(r, g, b);
}

/* -------------------------------------------------------------------- font */

/* 5x7 column font, bit 0 = top row. Order must match s_font_index. */
static const char s_font_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /.:-+";
static const uint8_t s_font[][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* B */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* C */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* E */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* F */
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* G */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* I */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* J */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* K */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* L */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* M */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* P */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* Q */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* R */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* S */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* T */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* V */
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, /* W */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* X */
    {0x07, 0x08, 0x70, 0x08, 0x07}, /* Y */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* Z */
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* space */
    {0x20, 0x10, 0x08, 0x04, 0x02}, /* / */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* . */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* : */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* - */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* + */
};

static const uint8_t *glyph(char c) {
    if (c >= 'a' && c <= 'z') c -= 32;
    const char *p = strchr(s_font_chars, c);
    if (!p || !c) return NULL;
    return s_font[p - s_font_chars];
}

/* Draw into the status canvas only. */
static void status_text(int x, int y, const char *s, uint16_t fg) {
    for (; *s; s++, x += 6) {
        const uint8_t *g = glyph(*s);
        if (!g) continue;
        for (int c = 0; c < 5; c++) {
            uint8_t bits = g[c];
            for (int r = 0; r < 7; r++) {
                if (!(bits & (1 << r))) continue;
                int px = x + c, py = y + r;
                if (px >= 0 && px < W && py >= 0 && py < STATUS_H)
                    s_status[py * W + px] = fg;
            }
        }
    }
}

/* ---------------------------------------------------------------- rendering */

#define C_BG      rgb565(0, 0, 0)
#define C_STATUS  rgb565(6, 8, 22)
#define C_TEXT    rgb565(110, 220, 255)
#define C_TEXT2   rgb565(150, 160, 180)
#define C_PEAK    rgb565(255, 210, 90)
#define C_GRID    rgb565(18, 22, 34)
#define C_MARK    rgb565(70, 70, 90)
#define C_HOLD    rgb565(70, 90, 120)

static void draw_status(unsigned fps) {
    for (int i = 0; i < STATUS_H * W; i++) s_status[i] = C_STATUS;
    char buf[32];
    snprintf(buf, sizeof(buf), "%uM %uM/S %uFPS", s_center_mhz, s_rate_hz / 1000000u, fps);
    status_text(4, 3, buf, C_TEXT);

    /* Current gain mode, right aligned on the first line. */
    if (sdr_gain_is_agc())
        status_text(202, 3, "AGC", rgb565(90, 200, 120));
    else {
        snprintf(buf, sizeof(buf), "G%d", sdr_gain_get());
        status_text(202, 3, buf, rgb565(220, 190, 90));
    }

    if (s_base_valid) {
        int f_khz = s_peak_khz;
        snprintf(buf, sizeof(buf), "PK %d.%d %+dDB", f_khz / 1000, (f_khz % 1000) / 100,
                 s_peak_db);
        status_text(4, 12, buf, C_PEAK);
        snprintf(buf, sizeof(buf), "NF %d", s_floor_db);
        status_text(150, 12, buf, C_TEXT2);
        status_text(200, 12, s_hold_on ? "HLD" : "", rgb565(90, 140, 190));
        if (s_clip_recent) status_text(120, 12, "CLP", rgb565(255, 60, 60));
    } else {
        status_text(4, 12, "ACQUIRING", C_TEXT2);
    }

    holo_display_set_window(0, 0, W, STATUS_H);
    for (int r = 0; r < STATUS_H; r += 8) {
        int n = STATUS_H - r < 8 ? STATUS_H - r : 8;
        memcpy(s_batch, &s_status[r * W], (size_t)n * W * sizeof(uint16_t));
        holo_display_write_pixels(s_batch, (size_t)n * W);
    }
}

static void draw_spectrum(void) {
    for (int x = 0; x < W; x++)
        s_hold_px[x] = (uint8_t)(((unsigned)s_hold[x] * SPEC_H) / 255);

    holo_display_set_window(0, SPEC_Y, W, SPEC_H);
    for (int r = 0; r < SPEC_H;) {
        int n = 0;
        for (; r < SPEC_H && n < 8; r++, n++) {
            /* Vertical gradient: blue at the baseline, red at the top. */
            uint16_t bar = jet((uint8_t)(255 - (r * 255) / (SPEC_H - 1)));
            int from_bottom = SPEC_H - 1 - r;
            bool grid = (r % 18 == 17);
            uint16_t *dst = &s_batch[n * W];
            for (int x = 0; x < W; x++) {
                int h = (s_col[x] * SPEC_H) / 255;
                uint16_t c;
                if (from_bottom < h)
                    c = bar;
                else if (s_hold_on && from_bottom == s_hold_px[x] && s_hold_px[x] > 1)
                    c = C_HOLD;
                else
                    c = grid ? C_GRID : C_BG;
                dst[x] = c;
            }
            /* Peak marker: dashed vertical line one pixel wide. */
            if ((r & 3) == 0) dst[s_peak_col] = C_PEAK;
            else if (dst[s_peak_col] == C_BG) dst[s_peak_col] = C_MARK;
            /* DC/LO centre: a dim tick every 8 rows, not a solid line. */
            if ((r & 7) == 0) dst[W / 2] = C_MARK;
        }
        holo_display_write_pixels(s_batch, (size_t)n * W);
    }
}

static void draw_waterfall(void) {
    holo_display_set_window(0, WF_Y, W, WF_H);
    for (int r = 0; r < WF_H;) {
        int n = 0;
        for (; r < WF_H && n < 8; r++, n++) {
            /* Newest sample at the top, older rows pushed downwards. */
            const uint8_t *row = s_wf[(s_wf_head - 1 - r + 2 * WF_H) % WF_H];
            uint16_t *dst = &s_batch[n * W];
            for (int x = 0; x < W; x++) dst[x] = jet(row[x]);
        }
        holo_display_write_pixels(s_batch, (size_t)n * W);
    }
}

/* Clear the panel to black once so no boot garbage is visible. */
static void fill_screen(uint16_t color) {
    for (int x = 0; x < W; x++) s_line[x] = color;
    holo_display_set_window(0, 0, W, HOLO_LCD_H);
    for (int y = 0; y < HOLO_LCD_H; y++) holo_display_write_pixels(s_line, W);
}

/* --------------------------------------------------------------------- loop */

/* Map the 240 columns onto the displayed span: 60 MHz of an 80 MS/s capture
 * shows 2410-2470 around a 2440 centre, with the quiet band edges trimmed. */
static void setup_bins(void) {
    unsigned view = s_view_hz < s_rate_hz ? s_view_hz : s_rate_hz;
    float bins_per_px = (float)FFT_N * (float)view / (float)s_rate_hz / (float)W;
    for (int x = 0; x <= W; x++) s_bin0[x] = (int)lrintf((x - W / 2) * bins_per_px);
}

static inline int16_t clamp16(int32_t v) {
    return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v);
}

static void poll_noop(void *ctx) { (void)ctx; }

/* FFT bin -> signed offset from the centre. Bin 0 is DC, bin N/2 is Nyquist. */
static inline int bin_offset(int b) { return b < FFT_N / 2 ? b : b - FFT_N; }

/* Spectrum display model
 * ----------------------
 * The raw spectrum is dominated by the receiver's analog response: a smooth
 * ~30 dB "hump" across the band plus common-mode jumps whenever the hardware
 * AGC changes gain. Neither is a signal, yet with plain auto-contrast they
 * fill the whole screen.
 *
 * So each of the 240 columns keeps its own slow noise baseline, tracked by
 * following the minimum (noise dips instantly) and creeping up very slowly
 * (1 dB every 16 frames). The display shows the excess over that baseline,
 * which flattens the filter shape and cancels AGC jumps; only content that
 * rises above the local noise floor - i.e. actual signals - stays visible.
 */
static void measure(void) {
    int col[W];
    s_min_db = s_max_db = 0;
    memset(s_hist, 0, sizeof(s_hist));

    for (int x = 0; x < W; x++) {
        int s0 = s_bin0[x], s1 = s_bin0[x + 1];
        if (s1 <= s0) s1 = s0 + 1;
        int m = 0;
        for (int s = s0; s < s1; s++) {
            int b = s < 0 ? s + FFT_N : (s >= FFT_N ? s - FFT_N : s);
            if (bin_offset(b) > -4 && bin_offset(b) < 4) continue; /* DC / LO leak */
            if (s_codes[b] > m) m = s_codes[b];
        }
        if (!m) m = 1;
        col[x] = m;
        s_hist[m]++;
        if (x == 0 || m < s_min_db) s_min_db = m;
        if (x == 0 || m > s_max_db) s_max_db = m;
    }

    /* Common-mode reference: the 10th percentile of this frame's columns.
     * A gain step moves every column by the same number of dB, so removing
     * this per-frame reference cancels such jumps in a single frame. Ten
     * percent keeps the reference in genuinely quiet spectrum even when a
     * wide 20 MHz channel occupies half of the 40 MHz span. */
    /* Wide view: reference on the median so the whole 80 MHz band (with a
     * 100 dB filter roll-off at the edges) does not saturate the middle. */
    int target = (s_clock == 1) ? (W * 95 / 100) : W / 10, acc = 0, ref = 0;
    for (int c = 0; c < 256; c++) {
        acc += s_hist[c];
        if (acc >= target) {
            ref = c;
            break;
        }
    }
    const int disp_span = (s_clock == 1) ? 60 : s_db_range;
    if (s_clock == 1) {
        /* Anchor the wide view at the 95th percentile and put the scale bottom
         * one display range below it, so the channel structure sits mid-screen
         * instead of clipping at the top. The 80 MHz band spans ~80 dB (filter
         * roll-off plus strong WiFi), hence the wider fixed range. */
        ref -= (disp_span - FLOOR_MARGIN_DB);
        if (ref < 0) ref = 0;
    }
    s_floor_db = ref;

    /* Bring the normalized level to a fixed nominal value so the baseline
     * arithmetic stays inside uint8_t. */
    for (int x = 0; x < W; x++) col[x] = col[x] - ref + 128;

    if (s_clock == 1) {
        /* 80 MHz wide view: a flat per-frame reference keeps the band shape
         * (and therefore every WiFi channel) visible. The adaptive per-column
         * baseline would absorb the static channels after a couple of seconds. */
        for (int x = 0; x < W; x++) s_base[x] = 128;
        s_base_valid = true;
    } else if (!s_base_valid) {
        for (int x = 0; x < W; x++) s_base[x] = (uint8_t)col[x];
        s_base_valid = true;
    } else {
        for (int x = 0; x < W; x++) {
            int b = s_base[x];
            int d = col[x] - b;
            if (d <= 0)
                s_base[x] = (uint8_t)col[x];
            else if (d > 20)
                s_base[x] = (uint8_t)(b + 1); /* quick recovery from a bad baseline */
            else if ((s_frame_no & 15) == 0 && b < 250)
                s_base[x] = (uint8_t)(b + 1);
        }
    }

    int span = disp_span;
    int best_excess = -128, peak_col = W / 2;
    for (int x = 0; x < W; x++) {
        int ex = col[x] - s_base[x];
        /* Never report the DC / LO-leakage columns as the peak. */
        if (x >= W / 2 - 2 && x <= W / 2 + 2) ex = 0;
        if (ex > best_excess) {
            best_excess = ex;
            peak_col = x;
        }
        int v = (ex - FLOOR_MARGIN_DB) * 255 / span;
        v = v < 0 ? 0 : (v > 255 ? 255 : v);
        s_col[x] = (uint8_t)v;
    }
    s_peak_col = peak_col;
    s_peak_db = best_excess < 0 ? 0 : best_excess;

    /* Refine the peak frequency with the strongest bin inside that column. */
    int s0 = s_bin0[peak_col], s1 = s_bin0[peak_col + 1];
    if (s1 <= s0) s1 = s0 + 1;
    int best = -1, best_bin = s0;
    for (int s = s0; s < s1; s++) {
        int b = s < 0 ? s + FFT_N : (s >= FFT_N ? s - FFT_N : s);
        if (s_codes[b] > best) {
            best = s_codes[b];
            best_bin = b;
        }
    }
    s_peak_khz = (int)s_center_mhz * 1000 + (bin_offset(best_bin) * (int)(s_rate_hz / 1000)) / FFT_N;

    if (s_hold_on) {
        for (int x = 0; x < W; x++) {
            int h = s_hold[x] > 2 ? s_hold[x] - 2 : 0;
            s_hold[x] = s_col[x] > h ? s_col[x] : (uint8_t)h;
        }
    }
    s_frame_no++;
}

/* AVG_CAPTURES acquisitions -> window -> FFT -> power average -> codes. */
static bool process_one_frame(spectrum_dc_t *dc) {
    memset(s_accum, 0, sizeof(s_accum));
    int peak = 0, clip_samples = 0;

    for (int pass = 0; pass < AVG_CAPTURES; pass++) {
        unsigned elapsed = 0;
        if (!sdr_capture_raw(FFT_N, s_clock, &elapsed)) return false;
        const uint32_t *w = sdr_samples();

        for (int j = 0; j < FFT_N; j++) {
            int32_t i = ((int32_t)(w[j] << 22)) >> 22;
            int32_t q = ((int32_t)(w[j] << 12)) >> 22;
            int ai = i < 0 ? -i : i, aq = q < 0 ? -q : q;
            if (ai > peak) peak = ai;
            if (aq > peak) peak = aq;
            if (ai >= CLIP_LEVEL) clip_samples++;
            if (aq >= CLIP_LEVEL) clip_samples++;
            s_fft[2 * j] = clamp16((i * s_window[j]) >> 9);
            s_fft[2 * j + 1] = clamp16((q * s_window[j]) >> 9);
        }
        spectrum_fft_poll(s_fft, FFT_N, dsps_fft_w_table_sc16, poll_noop, NULL);
        spectrum_dc_apply(dc, s_fft, FFT_N);

        /* Reorder bit-reversed power into frequency order (bin 0 = DC). */
        unsigned bin = 0;
        for (int j = 0; j < FFT_N; j++) {
            uint32_t p = spectrum_complex_power(s_fft[2 * j], s_fft[2 * j + 1]);
            uint32_t sum = s_accum[bin];
            s_accum[bin] = (sum > 0xFFFFFFFFu - p) ? 0xFFFFFFFFu : sum + p;
            unsigned bit = FFT_N >> 1;
            while (bin & bit) {
                bin ^= bit;
                bit >>= 1;
            }
            bin ^= bit;
        }
    }

    for (int b = 0; b < FFT_N; b++) s_codes[b] = spectrum_power_code(s_accum[b] / AVG_CAPTURES);
    /* A few rail samples are normal; a real overload saturates many. */
    s_clipped = clip_samples >= 16;
    s_clip_heavy = clip_samples >= 96;
    return true;
}


/* -------------------------------------------------------- Bluetooth mode */

/* One raw capture -> FFT -> power, then a burst search.
 *
 * Detection works on *linear* power, not the log power codes: at 80 MS/s a
 * single noise bin is only one or two LSBs, so 20*log10(power) is quantised
 * into 6 dB steps and a global median would report a "peak" in every frame.
 *
 * A burst is scored as (peak power) / (median power of a +-2 MHz window
 * around it). A 1 MHz Bluetooth packet stands out against that window;
 * a 20 MHz WiFi channel mostly fills it, so it scores lower. DC/LO bins at
 * the 2440 MHz centre are skipped, and clipped frames are dropped. */
#define BT_WINDOW_BINS 51 /* +-2 MHz at 80 MS/s (39 kHz per bin) */

static void bt_capture(spectrum_dc_t *dc, int *peak_bin, uint32_t *peak_score, int *peak_ch) {
    *peak_bin = 0;
    *peak_score = 0;
    *peak_ch = -1;
    unsigned elapsed = 0;
    if (!sdr_capture_raw(FFT_N, BT_CLOCK, &elapsed)) return;
    const uint32_t *w = sdr_samples();

    int peak_sample = 0, clip_samples = 0;
    for (int j = 0; j < FFT_N; j++) {
        int32_t i = ((int32_t)(w[j] << 22)) >> 22;
        int32_t q = ((int32_t)(w[j] << 12)) >> 22;
        int ai = i < 0 ? -i : i, aq = q < 0 ? -q : q;
        if (ai > peak_sample) peak_sample = ai;
        if (aq > peak_sample) peak_sample = aq;
        if (ai >= CLIP_LEVEL) clip_samples++;
        if (aq >= CLIP_LEVEL) clip_samples++;
        s_fft[2 * j] = clamp16((i * s_window[j]) >> 9);
        s_fft[2 * j + 1] = clamp16((q * s_window[j]) >> 9);
    }
    if (clip_samples >= 16) {
        s_bt_clipped++;
        gain_backoff_steps(clip_samples >= 96 ? 8 : 4);
        return;
    }
    spectrum_fft_poll(s_fft, FFT_N, dsps_fft_w_table_sc16, poll_noop, NULL);
    spectrum_dc_apply(dc, s_fft, FFT_N);

    unsigned bin = 0;
    uint32_t maxp = 0;
    int max_b = 0;
    for (int j = 0; j < FFT_N; j++) {
        uint32_t p = spectrum_complex_power(s_fft[2 * j], s_fft[2 * j + 1]);
        s_accum[bin] = p;
        s_bt_disp[bin] += p;
        if (bin_offset(bin) > -4 && bin_offset(bin) < 4) { /* DC / LO */ }
        else if (p > maxp) {
            maxp = p;
            max_b = bin;
        }
        unsigned bit = FFT_N >> 1;
        while (bin & bit) {
            bin ^= bit;
            bit >>= 1;
        }
        bin ^= bit;
    }

    if (!maxp) return;
    s_bt_disp_n++;

    /* Median of the window around the peak (linear power). */
    uint32_t vals[2 * BT_WINDOW_BINS + 1];
    int n = 0;
    int base = bin_offset(max_b);
    for (int d = -BT_WINDOW_BINS; d <= BT_WINDOW_BINS; d++) {
        int off = base + d;
        if (off > -4 && off < 4) continue;
        if (off < -(FFT_N / 2) || off >= FFT_N / 2) continue;
        int b = off < 0 ? off + FFT_N : off;
        vals[n++] = s_accum[b];
    }
    if (n < 8) return;
    for (int i = 1; i < n; i++) {
        uint32_t v = vals[i];
        int j = i - 1;
        while (j >= 0 && vals[j] > v) {
            vals[j + 1] = vals[j];
            j--;
        }
        vals[j + 1] = v;
    }
    uint32_t med = vals[n / 2];
    if (!med) med = 1;

    *peak_bin = max_b;
    *peak_score = (uint32_t)(((uint64_t)maxp << 8) / med);
    *peak_ch = (int)((bin_offset(max_b) * (int64_t)s_rate_hz / FFT_N + (int64_t)s_center_mhz * 1000000 -
                      (int64_t)BT_BASE_KHZ * 1000) /
                     1000000);
}

static void bt_step(spectrum_dc_t *dc) {
    int64_t t0 = esp_timer_get_time();
    int best_bin = 0, ch = -1;
    uint32_t score = 0;
    unsigned clipped_before = s_bt_clipped;
    bt_capture(dc, &best_bin, &score, &ch);
    if (s_bt_clipped != clipped_before) {
        s_last_clip_us = t0;
        if (++s_bt_clip_run >= 3) {
            gain_backoff();
            s_bt_clip_run = 0;
        }
    } else {
        s_bt_clip_run = 0;
    }
    s_bt_frames++;
    s_bt_frames_win++;

    if (ch >= 0 && ch < BT_CHANNELS && score >= s_bt_k_q8) {
        s_bt_occ[ch] = BT_BAR_MAX; /* light the channel for a moment */
        s_bt_last_ch = ch;
        if ((unsigned)ch < s_bt_ch_min) s_bt_ch_min = ch;
        if ((unsigned)ch > s_bt_ch_max) s_bt_ch_max = ch;
        s_bt_ch_sum += (unsigned)ch;
        s_bt_hits++;
        s_bt_hits_win++;
    }

    /* Bars fade so they show recent presence, not a cumulative history. */
    if ((s_bt_frames & 3) == 0)
        for (int c = 0; c < BT_CHANNELS; c++)
            if (s_bt_occ[c]) s_bt_occ[c]--;

    if (t0 - s_bt_draw_us >= BT_DRAW_US) {
        s_bt_draw_us = t0;
        if (s_bt_disp_n) {
            for (int b = 0; b < FFT_N; b++)
                s_codes[b] = spectrum_power_code(s_bt_disp[b] / (uint32_t)s_bt_disp_n);
            memset(s_bt_disp, 0, sizeof(s_bt_disp));
            s_bt_disp_n = 0;
            measure();
            memcpy(s_wf[s_wf_head], s_col, W);
            s_wf_head = (s_wf_head + 1) % WF_H;
            bt_draw();
        }
    }
}

static void bt_draw_map(void) {
    static const int adv_ch[3] = {0, 24, 60}; /* 2402 / 2426 / 2462 MHz */
    /* One vertical bar per 1 MHz channel: height = how recently it was hit.
     * BLE advertising channels are drawn in amber. */
    holo_display_set_window(0, BT_BAR_Y, W, BT_BAR_H);
    for (int r = 0; r < BT_BAR_H;) {
        int n = 0;
        for (; r < BT_BAR_H && n < 8; r++, n++) {
            int from_bottom = BT_BAR_H - 1 - r;
            uint16_t *dst = &s_batch[n * W];
            for (int x = 0; x < W; x++) {
                int ch = x * BT_CHANNELS / W;
                int h = s_bt_occ[ch];
                bool adv = ch == adv_ch[0] || ch == adv_ch[1] || ch == adv_ch[2];
                uint16_t c;
                if (from_bottom < h)
                    c = adv ? rgb565(255, 210, 60) : rgb565(80, 255, 150);
                else if (from_bottom == 0)
                    c = rgb565(26, 30, 40);
                else
                    c = C_BG;
                dst[x] = c;
            }
        }
        holo_display_write_pixels(s_batch, (size_t)n * W);
    }
}

static void bt_draw(void) {
    char buf[32];
    for (int i = 0; i < STATUS_H * W; i++) s_status[i] = C_STATUS;
    snprintf(buf, sizeof(buf), "BT %uM %uM/S", s_center_mhz, s_rate_hz / 1000000u);
    status_text(4, 3, buf, rgb565(120, 220, 255));
    snprintf(buf, sizeof(buf), "%uFR/S", s_bt_fps);
    status_text(178, 3, buf, C_TEXT2);
    snprintf(buf, sizeof(buf), "HITS %u", s_bt_hits);
    status_text(4, 12, buf, C_PEAK);
    snprintf(buf, sizeof(buf), "%u/S", s_bt_hps);
    status_text(102, 12, buf, C_PEAK);

    holo_display_set_window(0, 0, W, STATUS_H);
    for (int r = 0; r < STATUS_H; r++) holo_display_write_pixels(&s_status[r * W], W);

    draw_spectrum();

    /* Short waterfall above the hop map. */
    holo_display_set_window(0, WF_Y, W, BT_WF_H);
    for (int r = 0; r < BT_WF_H;) {
        int n = 0;
        for (; r < BT_WF_H && n < 8; r++, n++) {
            const uint8_t *row = s_wf[(s_wf_head - 1 - r + 2 * WF_H) % WF_H];
            uint16_t *dst = &s_batch[n * W];
            for (int x = 0; x < W; x++) dst[x] = jet(row[x]);
        }
        holo_display_write_pixels(s_batch, (size_t)n * W);
    }

    bt_draw_map();
}

static void bt_set_threshold(int db) {
    s_bt_threshold = db;
    s_bt_k_q8 = (uint32_t)(powf(10.0f, (float)db / 10.0f) * 256.0f + 0.5f);
}

static void bt_enter(void) {
    s_save_mhz = s_center_mhz;
    s_save_clock = s_clock;
    s_save_gain = sdr_gain_is_agc() ? -1 : sdr_gain_get();

    s_center_mhz = BT_CENTER_MHZ;
    s_clock = BT_CLOCK;
    apply_rate();
    sdr_set_gain(BT_GAIN);
    s_gain_ceiling = BT_GAIN;
    sdr_set_frequency(s_center_mhz);

    memset(s_bt_occ, 0, sizeof(s_bt_occ));
    s_bt_frames = s_bt_frames_win = s_bt_hits = s_bt_hits_win = 0;
    s_bt_fps = s_bt_hps = 0;
    s_bt_ch_min = 99;
    s_bt_ch_max = 0;
    s_bt_ch_sum = 0;
    bt_set_threshold(s_bt_threshold);
    s_bt_clipped = 0;
    s_bt_last_ch = -1;
    s_bt_draw_us = s_bt_log_us = 0;
    s_freeze = false;
    s_base_valid = false;
    s_bt_mode = true;
    memset(s_bt_disp, 0, sizeof(s_bt_disp));
    s_bt_disp_n = 0;
    printf("OK T 1 center=%u rate=%u gain=%d threshold=%d\n", s_center_mhz,
           s_rate_hz / 1000000u, BT_GAIN, s_bt_threshold);
}

static void bt_exit(void) {
    s_bt_mode = false;
    s_center_mhz = s_save_mhz;
    s_clock = s_save_clock;
    apply_rate();
    sdr_set_gain(s_save_gain);
    s_gain_ceiling = s_save_gain;
    sdr_set_frequency(s_center_mhz);
    s_base_valid = false;
    s_settle = 6;
    printf("OK T 0 F=%u R=%u\n", s_center_mhz, s_rate_hz / 1000000u);
}

/* ----------------------------------------------------------------- console */

static char s_cmd[64];
static int s_cmd_len;

static bool cmd_is(const char *a, const char *b) {
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return *a == 0 && *b == 0;
}

static void apply_rate(void) {
    s_rate_hz = s_clock == 0 ? 16000000u : s_clock == 1 ? 80000000u : 40000000u;
}

static void console_help(void) {
    printf("cmds: f <mhz|up|dn|ch1|ch6|ch11|ch13> | r <16|40|80> | v <view mhz> | g hw|<n> | d <db> | m | z | t [db] | p | i | h\n");
}

static void console_exec(char *line) {
    while (*line == ' ') line++;
    if (!*line) return;
    char *arg = strchr(line, ' ');
    if (arg) {
        *arg++ = 0;
        while (*arg == ' ') arg++;
    } else {
        arg = "";
    }

    if (cmd_is(line, "f")) {
        int mhz;
        if (cmd_is(arg, "up")) mhz = (int)s_center_mhz + 5;
        else if (cmd_is(arg, "dn") || cmd_is(arg, "down")) mhz = (int)s_center_mhz - 5;
        else if (cmd_is(arg, "ch1")) mhz = 2412;
        else if (cmd_is(arg, "ch6")) mhz = 2437;
        else if (cmd_is(arg, "ch11")) mhz = 2462;
        else if (cmd_is(arg, "ch13")) mhz = 2472;
        else mhz = atoi(arg);
        if (mhz >= 2400 && mhz <= 2500) {
            s_center_mhz = (unsigned)mhz;
            sdr_set_frequency(s_center_mhz);
            s_base_valid = false;
            s_settle = 8;
            printf("OK F %u\n", s_center_mhz);
        } else {
            printf("ERR freq (2400..2500)\n");
        }
    } else if (cmd_is(line, "r")) {
        int rate = atoi(arg);
        if (rate == 16) s_clock = 0;
        else if (rate == 40) s_clock = 2;
        else if (rate == 80) s_clock = 1;
        else {
            printf("ERR rate\n");
            return;
        }
        apply_rate();
        if (s_view_hz > s_rate_hz) s_view_hz = s_rate_hz;
        setup_bins();
        s_base_valid = false;
        s_settle = 8;
        printf("OK R %u V %u\n", s_rate_hz / 1000000u, s_view_hz / 1000000u);
    } else if (cmd_is(line, "g")) {
        if (cmd_is(arg, "hw") || cmd_is(arg, "agc") || !*arg) {
            sdr_set_gain(-1);
            s_base_valid = false;
            s_settle = 8;
            printf("OK G AGC\n");
        } else {
            int g = atoi(arg);
            if (sdr_set_gain(g)) {
                s_gain_ceiling = g;
                s_clip_run = 0;
                s_base_valid = false;
                s_settle = 8;
                printf("OK G %d\n", g);
            } else {
                printf("ERR gain 0..%d\n", sdr_gain_max());
            }
        }
    } else if (cmd_is(line, "d")) {
        int db = atoi(arg);
        if (db >= 10 && db <= 100) {
            s_db_range = db;
            printf("OK D %d\n", s_db_range);
        } else {
            printf("ERR db 10..100\n");
        }
    } else if (cmd_is(line, "v")) {
        int mhz = atoi(arg);
        if (mhz >= 10 && mhz <= 80) {
            s_view_hz = (unsigned)mhz * 1000000u;
            if (s_view_hz > s_rate_hz) s_view_hz = s_rate_hz;
            setup_bins();
            s_base_valid = false;
            s_settle = 2;
            printf("OK V %u\n", s_view_hz / 1000000u);
        } else {
            printf("ERR view 10..80\n");
        }
    } else if (cmd_is(line, "t")) {
        int db = atoi(arg);
        if (db >= 3 && db <= 40) {
            bt_set_threshold(db);
            printf("OK T TH=%d\n", s_bt_threshold);
            return;
        }
        bool enter = !s_bt_mode;
        if (cmd_is(arg, "on")) enter = true;
        else if (cmd_is(arg, "off")) enter = false;
        if (enter)
            bt_enter();
        else
            bt_exit();
    } else if (cmd_is(line, "z")) {
        s_freeze = !s_freeze;
        printf("OK Z %d\n", s_freeze);
    } else if (cmd_is(line, "m")) {
        s_hold_on = !s_hold_on;
        if (!s_hold_on) memset(s_hold, 0, sizeof(s_hold));
        printf("OK M %d\n", s_hold_on);
    } else if (cmd_is(line, "p")) {
        /* Numeric spectrum snapshot: 24 bands, dB above the local noise floor. */
        printf("SPEC F=%u R=%u", s_center_mhz, s_rate_hz / 1000000u);
        for (int i = 0; i < 24; i++) {
            int x0 = i * W / 24, x1 = (i + 1) * W / 24;
            int v = 0;
            for (int x = x0; x < x1; x++)
                if (s_col[x] > v) v = s_col[x];
            printf(" %d", FLOOR_MARGIN_DB + (v * s_db_range) / 255);
        }
        printf("\n");
    } else if (cmd_is(line, "i") && s_bt_mode) {
        printf("BTMODE F=%u R=%u GAIN=%d TH=%d FRAMES=%u HITS=%u CLIP=%u LASTCH=%d HEAP=%u\n",
               s_center_mhz, s_rate_hz / 1000000u, sdr_gain_get(), s_bt_threshold, s_bt_frames,
               s_bt_hits, s_bt_clipped, s_bt_last_ch, (unsigned)esp_get_free_heap_size());
    } else if (cmd_is(line, "i")) {
        printf("INFO F=%u R=%u V=%u AGC=%d GAIN=%d D=%d PEAK=%d.%d SNR=%d FLOOR=%d CLIP=%d HEAP=%u\n",
               s_center_mhz, s_rate_hz / 1000000u, s_view_hz / 1000000u, sdr_gain_is_agc(),
               sdr_gain_get(), s_db_range, s_peak_khz / 1000, (s_peak_khz % 1000) / 100, s_peak_db,
               s_floor_db, s_clipped, (unsigned)esp_get_free_heap_size());
    } else if (cmd_is(line, "h") || cmd_is(line, "?")) {
        console_help();
    } else {
        console_help();
    }
}

static void console_poll(void) {
    uint8_t buf[32];
    int n;
    while ((n = uart_read_bytes(UART_NUM_0, buf, sizeof(buf), 0)) > 0) {
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r' || c == '\n') {
                if (s_cmd_len) {
                    s_cmd[s_cmd_len] = 0;
                    console_exec(s_cmd);
                    s_cmd_len = 0;
                }
            } else if (s_cmd_len < (int)sizeof(s_cmd) - 1) {
                s_cmd[s_cmd_len++] = c;
            }
        }
    }
}

static void console_init(void) {
    const uart_config_t cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_0, &cfg);
    uart_set_pin(UART_NUM_0, 1, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);
}

/* A nearby 2.4 GHz transmitter drives the ADC into clipping. Clipped frames
 * are dropped (they smear energy across the band), so a high clip rate turns
 * into a frozen display. Back off the manual gain instead, and creep back up
 * once the band has been quiet for a while. */
static void gain_backoff_steps(int db) {
    if (sdr_gain_is_agc()) return;
    int64_t now = esp_timer_get_time();
    if (now - s_last_backoff_us < 80000) return; /* at most ~12 steps/s */
    s_last_backoff_us = now;
    int g = sdr_gain_get() - db;
    if (g < 6) g = 6;
    if (g == sdr_gain_get()) return;
    sdr_set_gain(g);
    s_base_valid = false;
    s_settle = 1;
}

static void gain_backoff(void) { gain_backoff_steps(3); }

static void gain_recover(int64_t now) {
    static int64_t last_us;
    if (sdr_gain_is_agc()) return;
    if (sdr_gain_get() >= s_gain_ceiling) return;
    if (now - s_last_clip_us < 10000000) return; /* 10 s of calm */
    if (now - last_us < 4000000) return;         /* +1 dB every 4 s */
    last_us = now;
    sdr_set_gain(sdr_gain_get() + 1);
}

/* -------------------------------------------------------------------- start */

void holo_app_start(void) {
    holo_display_init();
    fill_screen(0x0000);

    if (!spectrum_fft_init()) {
        printf("[sdr] FFT init failed\n");
        for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    spectrum_workspace_t ws = spectrum_workspace();
    s_fft = ws.fft;
    s_window = ws.window;
    s_codes = ws.frame;

    for (int j = 0; j < FFT_N; j++)
        s_window[j] = (int16_t)lrintf(16383.5f * (1.0f - cosf(2.0f * (float)M_PI * j / FFT_N)));
    setup_bins();

    memset(s_wf, 0, sizeof(s_wf));
    memset(s_hold, 0, sizeof(s_hold));
    s_wf_head = 0;

    console_init();
    apply_rate();
    sdr_set_frequency(s_center_mhz);
    printf("[sdr] HoloCubic SDR start: %u MHz, %u MS/s, %d-pt FFT, free heap %u\n", s_center_mhz,
           s_rate_hz / 1000000u, FFT_N, (unsigned)esp_get_free_heap_size());
    console_help();

    spectrum_dc_t dc = {0};
    /* The hardware AGC steps by tens of dB between captures on this chip,
     * which wrecks a continuous spectrum view. Manual gain is stable; ADC
     * clipping is reported as CLP on screen so it is easy to tune. */
    sdr_set_gain(DEFAULT_GAIN);

    unsigned frames = 0, fps = 0, capture_fail = 0, clip_frames = 0;
    int64_t fps_t0 = esp_timer_get_time();
    int64_t log_t0 = fps_t0;

    for (;;) {
        console_poll();

        if (s_bt_mode) {
            bt_step(&dc);
            int64_t now = esp_timer_get_time();
            if (now - s_bt_log_us >= 2000000) {
                s_bt_log_us = now;
                s_bt_fps = s_bt_frames_win / 2;
                s_bt_hps = s_bt_hits_win / 2;
                gain_recover(now);
                printf("BTSTAT %u %u %u ch=%u..%u avg=%u\n", s_bt_frames_win / 2,
                       s_bt_hits_win / 2, s_bt_hits, s_bt_ch_min, s_bt_ch_max,
                       s_bt_hits ? s_bt_ch_sum / s_bt_hits : 0);
                s_bt_frames_win = 0;
                s_bt_hits_win = 0;
            }
            vTaskDelay(1);
            continue;
        }

        if (s_freeze) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        /* Let the RF front-end settle after a retune before measuring: the
         * first captures after tuning are not representative and would skew
         * the noise baseline for tens of seconds. */
        if (s_settle > 0) {
            s_settle--;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* Each displayed frame averages AVG_CAPTURES acquisitions and pushes
         * one waterfall row (so the scroll rate equals the frame rate). */
        if (!process_one_frame(&dc)) {
            capture_fail++;
            if ((capture_fail & 31) == 1) printf("[sdr] capture failed (%u)\n", capture_fail);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        /* A clipped frame smears energy across the whole band; discard it
         * instead of letting it poison the waterfall and the baseline. */
        if (s_clipped) {
            clip_frames++;
            s_clip_recent = true;
            s_last_clip_us = esp_timer_get_time();
            /* Converge in a few frames, not seconds: a hard overload gets a
             * bigger step. Skipped frames mean the screen would otherwise
             * look frozen until the gain finally settles. */
            gain_backoff_steps(s_clip_heavy ? 8 : 4);
            vTaskDelay(1);
            continue;
        }

        measure();
        memcpy(s_wf[s_wf_head], s_col, W);
        s_wf_head = (s_wf_head + 1) % WF_H;

        draw_status(fps);
        draw_spectrum();
        draw_waterfall();

        frames++;
        int64_t now = esp_timer_get_time();
        if (now - fps_t0 >= 1000000) {
            fps = (unsigned)((uint64_t)frames * 1000000u / (uint64_t)(now - fps_t0));
            frames = 0;
            fps_t0 = now;
        }
        if (now - log_t0 >= 2000000) {
            log_t0 = now;
            s_clip_recent = false;
            gain_recover(now);
            printf("[sdr] fps=%u capfail=%u clipped=%u g=%d F=%uM R=%uM pk=%d.%dM snr=%ddB nf=%d heap=%u\n",
                   fps, capture_fail, clip_frames, sdr_gain_get(), s_center_mhz,
                   s_rate_hz / 1000000u, s_peak_khz / 1000, (s_peak_khz % 1000) / 100, s_peak_db,
                   s_floor_db, (unsigned)esp_get_free_heap_size());
        }
        /* Let the idle task run or the task watchdog fires every few seconds. */
        vTaskDelay(1);
    }
}
