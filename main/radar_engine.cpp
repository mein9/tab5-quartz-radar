#include "radar_engine.h"

#include <M5Unified.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <vector>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rtl_sdr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

const RadarBandDef kRadarBands[NUM_RADAR_BANDS] = {
    {"HF SW",    "1-28.8 MHz",   1000000,    28800000,   10000000,   SVC_HF},
    {"FM BCAST", "88-108 MHz",   88000000,   108000000,  96100000,   SVC_FM},
    {"AIRBAND",  "118-137 MHz",  118000000,  137000000,  121500000,  SVC_AIR},
    {"2M HAM",   "144-148 MHz",  144000000,  148000000,  146520000,  SVC_HAM},
    {"NOAA WX",  "162.4-162.6",  162000000,  163000000,  162475000,  SVC_NOAA},
    {"315 ISM",  "314.2-315.8",  314200000,  315800000,  315000000,  SVC_ISM},
    {"433 ISM",  "433.0-434.8",  433000000,  434800000,  433920000,  SVC_ISM},
    {"FRS/UHF",  "450-470 MHz",  450000000,  470000000,  462625000,  SVC_FRS},
    {"CELL 700", "663-798 MHz",  663000000,  798000000,  746000000,  SVC_CELL},
    {"CELL 850", "814-894 MHz",  814000000,  894000000,  869000000,  SVC_CELL},
    {"915 ISM",  "902-928 MHz",  902000000,  928000000,  915000000,  SVC_ISM},
    {"ADS-B/L",  "1089-1627M",   1089000000, 1627000000, 1090000000, SVC_ADSB},
};

const char *service_name(ServiceCat c) {
    static const char *const kNames[] = {
        "FM", "AIR", "NOAA", "HAM", "ISM", "FRS", "UHF", "CELL", "ADSB", "LBND", "HF", "UNK"
    };
    return (c <= SVC_UNK) ? kNames[c] : "UNK";
}

namespace {

const char *TAG = "quartz_radar";

constexpr float    kPi    = 3.14159265358979323846f;
constexpr float    kTwoPi = 2.0f * kPi;
constexpr uint32_t kSweepRate  = 2048000;  // 2.048 MSPS -> 1.000 kHz/bin FFT & exact 64x of 32 kHz audio!
constexpr uint32_t kAudioRate  = 32000;    // 2.048 MSPS / 64 = 32.000 kHz exact (zero stop/restart on LISTEN!)
constexpr size_t   kSettleBytes  = 24576;
constexpr size_t   kMeasureBytes = 16384;
constexpr size_t   kListenChunk  = 32768;  // 16384 IQ pairs = 8 ms @ 2.048 MSPS -> 256 PCM samples @ 32 kHz
constexpr size_t   kPcmPerBuf    = 1024;   // 4 chunks = 32 ms per speaker buffer

static const int kDefaultGains[] = {
    0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229,
    254, 280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496
};

float    s_hann[RADAR_FFT_SIZE];
float    s_tw_re[RADAR_FFT_SIZE / 2];
float    s_tw_im[RADAR_FFT_SIZE / 2];
uint16_t s_bitrev[RADAR_FFT_SIZE];
float    s_fft_re[RADAR_FFT_SIZE];
float    s_fft_im[RADAR_FFT_SIZE];
float    s_spec_db[RADAR_FFT_SIZE];

struct BandRange { uint32_t lo_hz, hi_hz; };
static const BandRange kSmartRanges[] = {
    {88000000,   108000000},
    {118000000,  137000000},
    {144000000,  148000000},
    {162000000,  163200000},
    {314200000,  315800000},
    {433000000,  434800000},
    {450000000,  470000000},
    {728000000,  756000000},
    {851000000,  894000000},
    {902000000,  928000000},
    {1089100000, 1090900000},
    {1574500000, 1576300000},
    {1625100000, 1626900000},
};

std::vector<uint32_t> s_smart_plan;
std::vector<uint32_t> s_full_plan;
std::vector<uint32_t> s_band_plan;

SemaphoreHandle_t s_mux = nullptr;
SemaphoreHandle_t s_spk_mux = nullptr;
esp_rtl_sdr_handle_t s_sdr = nullptr;
uint8_t *s_iq_buf = nullptr;

int16_t s_pcm_buf[3][kPcmPerBuf];
int     s_pcm_idx = 0;
size_t  s_pcm_fill = 0;
float   s_lpf_i = 0, s_lpf_q = 0, s_prev_i = 1, s_prev_q = 0, s_deemph = 0, s_dc = 0, s_agc = 0.1f;

// Shared requested controls
RadarMode s_req_mode        = RADAR_SMART;
int       s_req_band_idx    = 6;          // Default band: 433 ISM
uint32_t  s_req_ppm_center  = 433920000;
bool      s_req_gain_auto   = false;
int       s_req_gain_idx    = 18;
bool      s_req_ping        = true;
bool      s_req_listen      = false;
bool      s_req_paused      = false;
uint32_t  s_req_listen_hz   = 433920000;
uint8_t   s_audio_vol       = 170;
bool      s_clear_req       = false;

uint32_t  s_cur_rate        = 0;
bool      s_cur_gain_auto   = false;
int       s_cur_gain_val    = 328;
int       s_gains[32];
size_t    s_gain_count      = 0;
uint32_t  s_next_id         = 1;

volatile bool s_want_usb_cycle = false;
volatile bool s_want_new_ping  = false;
volatile bool s_want_alert_ping = false;

RadarSnapshot s_snap = {};

inline uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

void set_status_locked(RadarLinkState st, const char *fmt, ...) {
    s_snap.link = st;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_snap.status_text, sizeof(s_snap.status_text), fmt, ap);
    va_end(ap);
}

void usb_power_set(bool on) {
    constexpr uint8_t kAddr = 0x44, kBit = 1 << 3;
    constexpr uint32_t kHz = 400000;
    if (on) M5.In_I2C.bitOn(kAddr, 0x05, kBit, kHz);
    else    M5.In_I2C.bitOff(kAddr, 0x05, kBit, kHz);
    M5.In_I2C.bitOff(kAddr, 0x07, kBit, kHz);
    M5.In_I2C.bitOn(kAddr, 0x03, kBit, kHz);
}

void build_band_plan(int band_idx) {
    s_band_plan.clear();
    const RadarBandDef &b = kRadarBands[band_idx];
    if (band_idx == 11) {
        // ADS-B / L-Band focuses on 1090 ADS-B, 1575.4 GPS L1, 1626 Iridium
        s_band_plan.push_back(1090000000u);
        s_band_plan.push_back(1575420000u);
        s_band_plan.push_back(1626000000u);
        return;
    }
    if (b.hi_hz - b.lo_hz <= 1750000u) {
        s_band_plan.push_back((b.lo_hz + b.hi_hz) / 2);
    } else {
        for (uint32_t f = b.lo_hz + 875000u; f < b.hi_hz + 400000u; f += 1750000u) {
            s_band_plan.push_back(std::min(f, b.hi_hz - 400000u));
        }
    }
}

void init_fft_and_plans() {
    for (int i = 0; i < RADAR_FFT_SIZE; i++) {
        uint16_t r = 0;
        int x = i;
        for (int b = 0; b < 11; b++) {
            r = (uint16_t)((r << 1) | (x & 1));
            x >>= 1;
        }
        s_bitrev[i] = r;
        s_hann[i] = 0.5f * (1.0f - cosf(kTwoPi * i / (RADAR_FFT_SIZE - 1)));
    }
    for (int i = 0; i < RADAR_FFT_SIZE / 2; i++) {
        float ang = -kTwoPi * i / RADAR_FFT_SIZE;
        s_tw_re[i] = cosf(ang);
        s_tw_im[i] = sinf(ang);
    }

    s_smart_plan.clear();
    for (const auto &r : kSmartRanges) {
        if (r.hi_hz - r.lo_hz <= 1750000u) {
            s_smart_plan.push_back((r.lo_hz + r.hi_hz) / 2);
        } else {
            for (uint32_t f = r.lo_hz + 875000u; f < r.hi_hz + 400000u; f += 1750000u) {
                s_smart_plan.push_back(std::min(f, r.hi_hz - 400000u));
            }
        }
    }

    s_full_plan.clear();
    for (uint32_t f = 25000000u; f <= 1765000000u; f += 1750000u) {
        s_full_plan.push_back(f);
    }
    build_band_plan(s_req_band_idx);
}

void compute_averaged_fft(const uint8_t *iq, int n_avg, float *out_db, float *out_floor_db) {
    static float pwr_acc[RADAR_FFT_SIZE];
    memset(pwr_acc, 0, sizeof(pwr_acc));
    const float inv128 = 1.0f / 128.0f;

    for (int blk = 0; blk < n_avg; blk++) {
        const uint8_t *p = iq + (size_t)blk * RADAR_FFT_SIZE * 2;
        int32_t si = 0, sq = 0;
        for (int i = 0; i < RADAR_FFT_SIZE; i++) {
            si += p[2 * i];
            sq += p[2 * i + 1];
        }
        float mi = si * (1.0f / RADAR_FFT_SIZE);
        float mq = sq * (1.0f / RADAR_FFT_SIZE);

        for (int i = 0; i < RADAR_FFT_SIZE; i++) {
            float w = s_hann[i] * inv128;
            uint16_t br = s_bitrev[i];
            s_fft_re[br] = (p[2 * i] - mi) * w;
            s_fft_im[br] = (p[2 * i + 1] - mq) * w;
        }

        for (int len = 2; len <= RADAR_FFT_SIZE; len <<= 1) {
            int half = len >> 1;
            int step = RADAR_FFT_SIZE / len;
            for (int start = 0; start < RADAR_FFT_SIZE; start += len) {
                int tw = 0;
                for (int k = 0; k < half; k++) {
                    float wr = s_tw_re[tw];
                    float wi = s_tw_im[tw];
                    tw += step;
                    int u = start + k;
                    int v = u + half;
                    float tr = wr * s_fft_re[v] - wi * s_fft_im[v];
                    float ti = wr * s_fft_im[v] + wi * s_fft_re[v];
                    s_fft_re[v] = s_fft_re[u] - tr;
                    s_fft_im[v] = s_fft_im[u] - ti;
                    s_fft_re[u] += tr;
                    s_fft_im[u] += ti;
                }
            }
        }

        for (int i = 0; i < RADAR_FFT_SIZE; i++) {
            int src = (i + RADAR_FFT_SIZE / 2) & (RADAR_FFT_SIZE - 1);
            pwr_acc[i] += s_fft_re[src] * s_fft_re[src] + s_fft_im[src] * s_fft_im[src];
        }
    }

    const float norm = 1.0f / ((float)n_avg * (RADAR_FFT_SIZE * 0.5f) * (RADAR_FFT_SIZE * 0.5f));
    float vals[64];
    for (int k = 0; k < 64; k++) {
        int idx = 140 + (k * 1760) / 64;
        vals[k] = 10.0f * log10f(pwr_acc[idx] * norm + 1e-11f);
    }
    std::sort(vals, vals + 64);
    float floor_est = vals[22];

    for (int i = 0; i < RADAR_FFT_SIZE; i++) {
        float db = 10.0f * log10f(pwr_acc[i] * norm + 1e-11f);
        if (db < -100.0f) db = -100.0f;
        if (db > 0.0f) db = 0.0f;
        out_db[i] = db;
    }
    for (int d = -2; d <= 2; d++) {
        out_db[RADAR_FFT_SIZE / 2 + d] = std::min(out_db[RADAR_FFT_SIZE / 2 - 4], out_db[RADAR_FFT_SIZE / 2 + 4]);
    }
    if (out_floor_db) *out_floor_db = floor_est;
}

ServiceCat classify_service(double freq_hz, double *out_nominal_hz) {
    double mhz = freq_hz / 1e6;
    double raster = 25000.0;
    ServiceCat cat = SVC_UNK;

    if (mhz < 28.8) {
        cat = SVC_HF; raster = 5000.0;
    } else if (mhz >= 87.5 && mhz <= 108.2) {
        cat = SVC_FM;
        double ch = floor((freq_hz - 88100000.0) / 200000.0 + 0.5);
        *out_nominal_hz = 88100000.0 + ch * 200000.0;
        return cat;
    } else if (mhz >= 118.0 && mhz <= 137.0) {
        cat = SVC_AIR; raster = 25000.0;
    } else if (mhz >= 144.0 && mhz <= 148.0) {
        cat = SVC_HAM; raster = 5000.0;
    } else if (mhz >= 162.38 && mhz <= 162.58) {
        cat = SVC_NOAA; raster = 25000.0;
    } else if (mhz >= 314.5 && mhz <= 315.5) {
        cat = SVC_ISM; *out_nominal_hz = 315000000.0; return cat;
    } else if (mhz >= 433.0 && mhz <= 434.8) {
        cat = SVC_ISM;
        if (fabs(freq_hz - 433920000.0) < 120000.0) { *out_nominal_hz = 433920000.0; return cat; }
        raster = 25000.0;
    } else if (mhz >= 462.5 && mhz <= 467.8) {
        cat = SVC_FRS; raster = 12500.0;
    } else if (mhz >= 420.0 && mhz <= 512.0) {
        cat = SVC_UHF; raster = 12500.0;
    } else if ((mhz >= 663.0 && mhz <= 895.0) || (mhz >= 1710.0 && mhz <= 1766.0)) {
        cat = SVC_CELL; raster = 100000.0;
    } else if (mhz >= 902.0 && mhz <= 928.0) {
        cat = SVC_ISM; raster = 100000.0;
    } else if (mhz >= 1089.0 && mhz <= 1091.0) {
        cat = SVC_ADSB; *out_nominal_hz = 1090000000.0; return cat;
    } else if (mhz >= 1525.0 && mhz <= 1660.0) {
        cat = SVC_LBAND; raster = 25000.0;
    }

    *out_nominal_hz = floor(freq_hz / raster + 0.5) * raster;
    return cat;
}

float freq_to_radar_angle(uint32_t hz, RadarMode mode, uint32_t lo_hz, uint32_t hi_hz) {
    if (mode == RADAR_BAND && hi_hz > lo_hz) {
        double u = ((double)hz - (double)lo_hz) / ((double)hi_hz - (double)lo_hz);
        return (float)(std::clamp(u, 0.0, 1.0) * 360.0);
    }
    double f = std::clamp<double>(hz, 24e6, 1766e6);
    double u = (log(f) - log(24e6)) / (log(1766e6) - log(24e6));
    return (float)(u * 360.0);
}

void upsert_emitter_locked(double exact_hz, float power_db, float snr_db, uint16_t bw_khz, uint32_t t_ms) {
    double tol_hz = (bw_khz > 60) ? 45000.0 : 14000.0;
    int match = -1;
    double best_diff = tol_hz;
    for (int i = 0; i < s_snap.emitter_count; i++) {
        double d = fabs(s_snap.emitters[i].freq_hz - exact_hz);
        if (d < best_diff) { best_diff = d; match = i; }
    }

    double nom_hz = exact_hz;
    ServiceCat svc = classify_service(exact_hz, &nom_hz);
    float cfo_ppm = (float)(((exact_hz - nom_hz) / std::max(nom_hz, 1.0)) * 1e6);
    cfo_ppm = std::clamp(cfo_ppm, -99.9f, 99.9f);

    if (match < 0) {
        if (s_snap.emitter_count < MAX_EMITTERS) {
            match = s_snap.emitter_count++;
        } else {
            int victim = 0;
            for (int i = 1; i < MAX_EMITTERS; i++) {
                if (s_snap.emitters[i].last_seen_ms < s_snap.emitters[victim].last_seen_ms) victim = i;
            }
            match = victim;
        }
        Emitter &e = s_snap.emitters[match];
        memset(&e, 0, sizeof(e));
        e.id = s_next_id++;
        e.freq_hz = exact_hz;
        e.base_freq_hz = exact_hz;
        e.nominal_hz = nom_hz;
        e.cfo_ppm = cfo_ppm;
        e.avg_ppm = cfo_ppm;
        e.power_db = power_db;
        e.peak_power_db = power_db;
        e.snr_db = snr_db;
        e.bw_khz = bw_khz;
        e.hits = 1;
        e.first_seen_ms = t_ms;
        e.last_seen_ms = t_ms;
        e.svc = svc;
        e.flags = EFLAG_NEW;
        e.ppm_hist[0] = 0.0f;
        e.hist_count = 1;
        e.hist_head = 1;
        if (s_req_ping) s_want_new_ping = true;
    } else {
        Emitter &e = s_snap.emitters[match];
        float prev_rel = (float)(((e.freq_hz - e.base_freq_hz) / std::max(e.base_freq_hz, 1.0)) * 1e6);
        float rel_ppm  = (float)(((exact_hz - e.base_freq_hz) / std::max(e.base_freq_hz, 1.0)) * 1e6);
        rel_ppm = std::clamp(rel_ppm, -50.0f, 50.0f);

        e.freq_hz = 0.4f * e.freq_hz + 0.6f * exact_hz;
        e.cfo_ppm = cfo_ppm;
        e.avg_ppm = 0.8f * e.avg_ppm + 0.2f * cfo_ppm;
        float step_j = fabsf(rel_ppm - prev_rel);
        e.jitter_ppm = 0.75f * e.jitter_ppm + 0.25f * step_j;
        if (fabsf(rel_ppm) > e.max_drift_ppm) e.max_drift_ppm = fabsf(rel_ppm);

        e.power_db = 0.45f * e.power_db + 0.55f * power_db;
        if (power_db > e.peak_power_db) e.peak_power_db = power_db;
        e.snr_db = snr_db;
        e.bw_khz = (uint16_t)((e.bw_khz + bw_khz) / 2);
        e.hits++;
        e.last_seen_ms = t_ms;
        e.svc = svc;

        e.ppm_hist[e.hist_head] = rel_ppm;
        e.hist_head = (e.hist_head + 1) % SPARK_LEN;
        if (e.hist_count < SPARK_LEN) e.hist_count++;

        uint8_t fl = 0;
        if (t_ms - e.first_seen_ms < 12000u) fl |= EFLAG_NEW;
        if (e.hits >= 3 && (e.max_drift_ppm > 3.5f || e.jitter_ppm > 1.8f)) {
            if (!(e.flags & EFLAG_DRIFT) && s_req_ping) s_want_alert_ping = true;
            fl |= EFLAG_DRIFT;
        }
        if (e.hits >= 2 && (e.peak_power_db - e.power_db > 10.0f)) fl |= EFLAG_BURST;
        e.flags = fl;
    }
}

void detect_slice_peaks(uint32_t center_hz, uint32_t sample_rate, const float *db, float floor_db, uint32_t t_ms) {
    const float bin_hz = (float)sample_rate / (float)RADAR_FFT_SIZE;
    const float thresh = floor_db + 11.5f;
    const int lo_bin = 140;
    const int hi_bin = RADAR_FFT_SIZE - 140;

    int bin = lo_bin;
    int found = 0;
    while (bin < hi_bin && found < 6) {
        if (db[bin] < thresh) { bin++; continue; }
        int peak_bin = bin;
        while (bin < hi_bin && db[bin] >= floor_db + 6.0f) {
            if (db[bin] > db[peak_bin]) peak_bin = bin;
            bin++;
        }
        if (abs(peak_bin - RADAR_FFT_SIZE / 2) <= 3) continue;

        float ym = db[peak_bin - 1];
        float y0 = db[peak_bin];
        float yp = db[peak_bin + 1];
        float denom = (ym - 2.0f * y0 + yp);
        float delta = (fabsf(denom) > 1e-4f) ? (0.5f * (ym - yp) / denom) : 0.0f;
        delta = std::clamp(delta, -0.5f, 0.5f);

        float bw_thr = y0 - 10.0f;
        int bl = peak_bin, br = peak_bin;
        while (bl > lo_bin && db[bl] >= bw_thr && (peak_bin - bl) < 180) bl--;
        while (br < hi_bin && db[br] >= bw_thr && (br - peak_bin) < 180) br++;
        uint16_t bw_khz = (uint16_t)std::max(1, (int)lroundf((br - bl) * bin_hz / 1000.0f));

        double exact_hz = (double)center_hz + ((double)peak_bin + (double)delta - RADAR_FFT_SIZE / 2.0) * (double)bin_hz;
        float snr = y0 - floor_db;

        xSemaphoreTake(s_mux, portMAX_DELAY);
        upsert_emitter_locked(exact_hz, y0, snr, bw_khz, t_ms);
        xSemaphoreGive(s_mux);
        found++;
    }
}

void update_mini_spec(const float *db) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    int base = RADAR_FFT_SIZE / 2 - 256;
    for (int i = 0; i < MINI_SPEC_BINS; i++) {
        float mx = -100.0f;
        for (int k = 0; k < 4; k++) {
            float v = db[base + i * 4 + k];
            if (v > mx) mx = v;
        }
        s_snap.mini_spec[i] = mx;
    }
    xSemaphoreGive(s_mux);
}

bool read_chunk(uint8_t *dst, size_t want) {
    size_t got = 0;
    int misses = 0;
    while (got < want && misses < 25) {
        size_t n = 0;
        esp_err_t err = esp_rtl_sdr_read(s_sdr, dst + got, want - got, 100, &n);
        if (err == ESP_OK && n > 0) {
            got += n;
            misses = 0;
        } else {
            if (esp_rtl_sdr_get_state(s_sdr) != ESP_RTL_SDR_STATE_STREAMING) return false;
            misses++;
        }
    }
    return got == want;
}

void load_gain_ladder() {
    size_t cnt = 0;
    if (esp_rtl_sdr_get_tuner_gains(s_sdr, s_gains, 32, &cnt) == ESP_OK && cnt > 0) {
        s_gain_count = cnt;
    } else {
        s_gain_count = sizeof(kDefaultGains) / sizeof(kDefaultGains[0]);
        memcpy(s_gains, kDefaultGains, sizeof(kDefaultGains));
    }
    if (s_req_gain_idx >= (int)s_gain_count) s_req_gain_idx = (int)s_gain_count - 1;
}

void apply_gain(bool on_start) {
    if (s_req_gain_auto) {
        if (on_start || !s_cur_gain_auto) {
            esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_AUTO);
        }
    } else {
        int g = (s_gain_count > 0) ? s_gains[s_req_gain_idx] : 328;
        if (on_start || s_cur_gain_auto) {
            esp_rtl_sdr_set_tuner_gain_mode(s_sdr, ESP_RTL_SDR_GAIN_MODE_MANUAL);
        }
        if (on_start || s_cur_gain_auto || g != s_cur_gain_val) {
            esp_rtl_sdr_set_tuner_gain(s_sdr, g);
            s_cur_gain_val = g;
        }
    }
    s_cur_gain_auto = s_req_gain_auto;
}

// Crisp 32 kHz audio demod directly from 2.048 MSPS (exact 64x decimation: 8x -> 256 kHz -> 8x -> 32 kHz)
// Runs on the exact same live stream as the radar sweep — ZERO stop/restart when toggling LISTEN!
void demod_and_play_listen(uint32_t freq_hz, const uint8_t *iq, size_t bytes, uint8_t vol) {
    if (vol == 0) { s_pcm_fill = 0; return; }
    const size_t n_out = bytes / 128;  // 64 IQ pairs = 128 bytes -> 1 PCM sample @ 32 kHz
    const float inv128 = 1.0f / 128.0f;
    bool is_wfm = (freq_hz >= 87500000u && freq_hz <= 108200000u);
    bool is_am  = (freq_hz < 28800000u) || (freq_hz >= 118000000u && freq_hz <= 137000000u);

    int16_t tmp[512];
    const size_t count = std::min<size_t>(n_out, 512);
    const uint8_t *p = iq;
    for (size_t s = 0; s < count; s++) {
        float y = 0.0f;
        if (is_wfm) {
            // 8x boxcar (2.048 MHz -> 256 kHz) -> polar FM disc -> 8x audio decimate (32 kHz)
            float acc = 0.0f;
            for (int d = 0; d < 8; d++) {
                int32_t si = (int32_t)p[0] + p[2] + p[4] + p[6] + p[8] + p[10] + p[12] + p[14] - 1020;
                int32_t sq = (int32_t)p[1] + p[3] + p[5] + p[7] + p[9] + p[11] + p[13] + p[15] - 1020;
                p += 16;
                float fi = si * (inv128 * 0.125f), fq = sq * (inv128 * 0.125f);
                float re = fi * s_prev_i + fq * s_prev_q;
                float im = fq * s_prev_i - fi * s_prev_q;
                s_prev_i = fi; s_prev_q = fq;
                acc += atan2f(im, re + 1e-9f);
            }
            s_deemph += 0.294f * (acc * 0.125f - s_deemph);  // 75 us @ 32 kHz
            s_dc += 0.002f * (s_deemph - s_dc);
            y = (s_deemph - s_dc) * 20000.0f;
        } else {
            // 8x boxcar (256 kHz) -> LPF -> 8x decimate (32 kHz)
            float ci = 0, cq = 0;
            for (int d = 0; d < 8; d++) {
                int32_t si = (int32_t)p[0] + p[2] + p[4] + p[6] + p[8] + p[10] + p[12] + p[14] - 1020;
                int32_t sq = (int32_t)p[1] + p[3] + p[5] + p[7] + p[9] + p[11] + p[13] + p[15] - 1020;
                p += 16;
                s_lpf_i += 0.16f * (si * (inv128 * 0.125f) - s_lpf_i);
                s_lpf_q += 0.16f * (sq * (inv128 * 0.125f) - s_lpf_q);
                ci += s_lpf_i; cq += s_lpf_q;
            }
            ci *= 0.125f; cq *= 0.125f;
            if (is_am) {
                float env = sqrtf(ci * ci + cq * cq);
                s_dc += 0.002f * (env - s_dc);
                float ac = env - s_dc;
                float mg = fabsf(ac);
                s_agc += (mg > s_agc ? 0.05f : 0.001f) * (mg - s_agc);
                y = ac * std::min(100000.0f, 11000.0f / (s_agc + 0.015f));
            } else {
                float re = ci * s_prev_i + cq * s_prev_q;
                float im = cq * s_prev_i - ci * s_prev_q;
                s_prev_i = ci; s_prev_q = cq;
                s_deemph += 0.25f * (atan2f(im, re + 1e-9f) - s_deemph);
                s_dc += 0.003f * (s_deemph - s_dc);
                y = (s_deemph - s_dc) * 14000.0f;
            }
        }
        tmp[s] = (int16_t)std::clamp(y, -30000.0f, 30000.0f);
    }

    size_t off = 0;
    while (off < count) {
        size_t take = std::min(count - off, kPcmPerBuf - s_pcm_fill);
        memcpy(s_pcm_buf[s_pcm_idx] + s_pcm_fill, tmp + off, take * sizeof(int16_t));
        s_pcm_fill += take;
        off += take;
        if (s_pcm_fill >= kPcmPerBuf) {
            if (xSemaphoreTake(s_spk_mux, pdMS_TO_TICKS(5)) == pdTRUE) {
                if (M5.Speaker.isPlaying(0) < 2) {
                    M5.Speaker.playRaw(s_pcm_buf[s_pcm_idx], kPcmPerBuf, kAudioRate, false, 1, 0, false);
                    s_pcm_idx = (s_pcm_idx + 1) % 3;
                }
                xSemaphoreGive(s_spk_mux);
            }
            s_pcm_fill = 0;
        }
    }
}

void radar_worker_task(void *) {
    s_iq_buf = (uint8_t *)heap_caps_malloc(std::max(kSettleBytes, kListenChunk), MALLOC_CAP_SPIRAM);
    if (!s_iq_buf) { vTaskDelete(nullptr); return; }

    esp_rtl_sdr_config_t cfg;
    esp_rtl_sdr_config_default(&cfg);
    cfg.delivery_mode = ESP_RTL_SDR_DELIVERY_READ;
    cfg.transfer_bytes = 16384;
    cfg.transfer_count = 6;

    esp_err_t err = esp_rtl_sdr_install(&cfg, &s_sdr);
    if (err != ESP_OK) {
        xSemaphoreTake(s_mux, portMAX_DELAY);
        set_status_locked(RLINK_ERROR, "USB Host failed (%s)", esp_rtl_sdr_err_to_name(err));
        xSemaphoreGive(s_mux);
        vTaskDelete(nullptr);
        return;
    }
    esp_log_level_set("esp_rtl_sdr", ESP_LOG_WARN);

    int misses = 0, cycles = 0;
    size_t plan_idx = 0;
    RadarMode active_mode = RADAR_SMART;
    int active_band = s_req_band_idx;
    uint32_t active_ppm_center = s_req_ppm_center;
    uint32_t cur_tuner_hz = 0;

    for (;;) {
        RadarMode want_mode;
        int want_band, want_gain_idx;
        uint32_t want_ppm_center, want_listen_hz;
        bool want_auto, want_listen, want_paused, clr;
        uint8_t vol;

        xSemaphoreTake(s_mux, portMAX_DELAY);
        want_mode       = s_req_mode;
        want_band       = s_req_band_idx;
        want_ppm_center = s_req_ppm_center;
        want_auto       = s_req_gain_auto;
        want_gain_idx   = s_req_gain_idx;
        want_listen     = s_req_listen;
        want_paused     = s_req_paused;
        want_listen_hz  = s_req_listen_hz;
        vol             = s_audio_vol;
        clr             = s_clear_req;
        s_clear_req     = false;
        xSemaphoreGive(s_mux);

        bool plan_changed = (want_mode != active_mode) ||
                            (want_mode == RADAR_BAND && want_band != active_band) ||
                            (want_mode == RADAR_PPM && want_ppm_center != active_ppm_center);
        if (clr || plan_changed) {
            if (want_band != active_band) build_band_plan(want_band);
            xSemaphoreTake(s_mux, portMAX_DELAY);
            s_snap.emitter_count = 0;
            s_snap.new_count = 0;
            s_snap.alert_count = 0;
            s_snap.pass_count = 0;
            s_snap.pass_progress = 0;
            s_snap.mode = want_mode;
            s_snap.band_idx = want_band;
            s_snap.band_lo_hz = kRadarBands[want_band].lo_hz;
            s_snap.band_hi_hz = kRadarBands[want_band].hi_hz;
            s_snap.ppm_center_hz = want_ppm_center;
            xSemaphoreGive(s_mux);
            active_mode = want_mode;
            active_band = want_band;
            active_ppm_center = want_ppm_center;
            plan_idx = 0;
        }

        // Unified 2.048 MSPS stream for BOTH Sweep & Listen — ZERO USB stop/restart on LISTEN!
        const uint32_t want_rate = kSweepRate;
        bool streaming = (esp_rtl_sdr_get_state(s_sdr) == ESP_RTL_SDR_STATE_STREAMING);

        if (!streaming) {
            size_t cnt = 0;
            esp_rtl_sdr_refresh_device_list(s_sdr);
            esp_rtl_sdr_get_device_count(s_sdr, &cnt);
            if (cnt == 0) {
                size_t on_bus = 0;
                esp_rtl_sdr_usb_device_count(&on_bus);
                xSemaphoreTake(s_mux, portMAX_DELAY);
                s_snap.dongle_name[0] = '\0';
                set_status_locked(RLINK_WAITING,
                                  on_bus ? "USB device seen — not supported RTL-SDR"
                                         : "Plug RTL-SDR Blog V4 into Tab5 USB-A");
                xSemaphoreGive(s_mux);
                if (!on_bus && ++misses % 10 == 0 && cycles < 3) {
                    cycles++;
                    s_want_usb_cycle = true;
                }
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
            misses = 0; cycles = 0;
            xSemaphoreTake(s_mux, portMAX_DELAY);
            set_status_locked(RLINK_STARTING, "Starting RTL-SDR Blog V4...");
            xSemaphoreGive(s_mux);

            if (esp_rtl_sdr_get_state(s_sdr) == ESP_RTL_SDR_STATE_FAULT) esp_rtl_sdr_reset(s_sdr);

            uint32_t init_hz = want_listen ? want_listen_hz
                                           : (want_mode == RADAR_PPM ? want_ppm_center
                                           : (want_mode == RADAR_BAND ? s_band_plan[0] : s_smart_plan[0]));
            err = esp_rtl_sdr_start_hz(s_sdr, init_hz, want_rate);
            if (err != ESP_OK) {
                xSemaphoreTake(s_mux, portMAX_DELAY);
                set_status_locked(RLINK_ERROR, "Start failed (%s)", esp_rtl_sdr_err_to_name(err));
                xSemaphoreGive(s_mux);
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            load_gain_ladder();
            apply_gain(true);
            s_cur_rate = want_rate;
            cur_tuner_hz = init_hz;
            vTaskDelay(pdMS_TO_TICKS(120));

            const char *prof = esp_rtl_sdr_profile_to_name(esp_rtl_sdr_get_profile(s_sdr));
            xSemaphoreTake(s_mux, portMAX_DELAY);
            snprintf(s_snap.dongle_name, sizeof(s_snap.dongle_name), "%s", prof);
            s_snap.gain_auto = s_cur_gain_auto;
            s_snap.gain_tenth_db = s_cur_gain_val;
            set_status_locked(RLINK_RUNNING, "Sweeping with %s", prof);
            xSemaphoreGive(s_mux);
            ESP_LOGI(TAG, "Quartz Radar streaming %s @ %lu SPS", prof, (unsigned long)want_rate);
        }

        int want_g = (s_gain_count > 0) ? s_gains[want_gain_idx] : 328;
        if (want_auto != s_cur_gain_auto || (!want_auto && want_g != s_cur_gain_val)) {
            apply_gain(false);
            xSemaphoreTake(s_mux, portMAX_DELAY);
            s_snap.gain_auto = s_cur_gain_auto;
            s_snap.gain_tenth_db = s_cur_gain_val;
            xSemaphoreGive(s_mux);
        }

        if (want_paused) {
            // Drain incoming IQ quietly so the pull-ring stays clean while sweep & display stay frozen
            size_t dummy_n = 0;
            esp_rtl_sdr_read(s_sdr, s_iq_buf, kMeasureBytes, 40, &dummy_n);
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        if (want_listen) {
            if (cur_tuner_hz != want_listen_hz) {
                if (esp_rtl_sdr_retune_hz(s_sdr, want_listen_hz) == ESP_OK) cur_tuner_hz = want_listen_hz;
            }
            if (!read_chunk(s_iq_buf, kListenChunk)) {
                esp_rtl_sdr_stop(s_sdr, 1500);
                continue;
            }
            demod_and_play_listen(cur_tuner_hz, s_iq_buf, kListenChunk, vol);
            static int ldiv = 0;
            if ((++ldiv & 3) == 0) {
                float fl = -85.0f;
                compute_averaged_fft(s_iq_buf, 4, s_spec_db, &fl);
                update_mini_spec(s_spec_db);
                detect_slice_peaks(cur_tuner_hz, kSweepRate, s_spec_db, fl, now_ms());
                xSemaphoreTake(s_mux, portMAX_DELAY);
                s_snap.cur_freq_hz = cur_tuner_hz;
                s_snap.slice_floor_db = fl;
                s_snap.listening = true;
                s_snap.listen_freq_hz = cur_tuner_hz;
                xSemaphoreGive(s_mux);
            }
            continue;
        }

        uint32_t target_hz = want_ppm_center;
        size_t plan_len = 1;
        if (want_mode == RADAR_SMART) {
            plan_len = s_smart_plan.size();
            if (plan_idx >= plan_len) plan_idx = 0;
            target_hz = s_smart_plan[plan_idx];
        } else if (want_mode == RADAR_FULL) {
            plan_len = s_full_plan.size();
            if (plan_idx >= plan_len) plan_idx = 0;
            target_hz = s_full_plan[plan_idx];
        } else if (want_mode == RADAR_BAND) {
            plan_len = s_band_plan.size();
            if (plan_idx >= plan_len) plan_idx = 0;
            target_hz = s_band_plan[plan_idx];
        }

        if (target_hz != cur_tuner_hz) {
            if (esp_rtl_sdr_retune_hz(s_sdr, target_hz) != ESP_OK) {
                plan_idx = (plan_idx + 1) % plan_len;
                continue;
            }
            cur_tuner_hz = target_hz;
            if (!read_chunk(s_iq_buf, kSettleBytes)) {
                esp_rtl_sdr_stop(s_sdr, 1500);
                continue;
            }
        }

        if (!read_chunk(s_iq_buf, kMeasureBytes)) {
            esp_rtl_sdr_stop(s_sdr, 1500);
            continue;
        }

        uint32_t t_ms = now_ms();
        float fl = -85.0f;
        compute_averaged_fft(s_iq_buf, 4, s_spec_db, &fl);
        detect_slice_peaks(cur_tuner_hz, kSweepRate, s_spec_db, fl, t_ms);
        update_mini_spec(s_spec_db);

        bool wrapped = false;
        if (want_mode != RADAR_PPM) {
            plan_idx++;
            if (plan_idx >= plan_len) { plan_idx = 0; wrapped = true; }
        }

        xSemaphoreTake(s_mux, portMAX_DELAY);
        s_snap.cur_freq_hz = cur_tuner_hz;
        s_snap.listening = false;
        s_snap.slice_floor_db = fl;
        if (want_mode == RADAR_PPM) {
            s_snap.sweep_angle_deg = fmodf((float)t_ms * 0.14f, 360.0f);
            s_snap.pass_progress = 1.0f;
            s_snap.pass_count++;
        } else {
            s_snap.sweep_angle_deg = freq_to_radar_angle(cur_tuner_hz, want_mode,
                                                         s_snap.band_lo_hz, s_snap.band_hi_hz);
            s_snap.pass_progress = (float)plan_idx / (float)std::max<size_t>(plan_len, 1);
            if (wrapped) s_snap.pass_count++;
        }
        int n_new = 0, n_alert = 0;
        for (int i = 0; i < s_snap.emitter_count; i++) {
            if (t_ms - s_snap.emitters[i].first_seen_ms >= 12000u) s_snap.emitters[i].flags &= ~EFLAG_NEW;
            if (s_snap.emitters[i].flags & EFLAG_NEW) n_new++;
            if (s_snap.emitters[i].flags & EFLAG_DRIFT) n_alert++;
        }
        s_snap.new_count = n_new;
        s_snap.alert_count = n_alert;
        xSemaphoreGive(s_mux);
    }
}

} // namespace

void radar_usb_power_init() {
    usb_power_set(false);
    vTaskDelay(pdMS_TO_TICKS(500));
    usb_power_set(true);
    bool on = (M5.In_I2C.readRegister8(0x44, 0x05, 400000) & (1 << 3)) != 0;
    ESP_LOGI(TAG, "Tab5 USB-A 5V VBUS: %s", on ? "ON" : "FAILED");
}

void radar_usb_power_off() {
    usb_power_set(false);
    ESP_LOGI(TAG, "Tab5 USB-A 5V VBUS: OFF");
}

void radar_usb_power_poll() {
    if (s_want_usb_cycle) {
        s_want_usb_cycle = false;
        usb_power_set(false);
        vTaskDelay(pdMS_TO_TICKS(500));
        usb_power_set(true);
    }
    if (s_want_new_ping) {
        s_want_new_ping = false;
        if (s_audio_vol > 0 && !s_req_listen && s_spk_mux &&
            xSemaphoreTake(s_spk_mux, pdMS_TO_TICKS(5)) == pdTRUE) {
            M5.Speaker.tone(1568, 22, 1, true);
            xSemaphoreGive(s_spk_mux);
        }
    }
    if (s_want_alert_ping) {
        s_want_alert_ping = false;
        if (s_audio_vol > 0 && !s_req_listen && s_spk_mux &&
            xSemaphoreTake(s_spk_mux, pdMS_TO_TICKS(5)) == pdTRUE) {
            M5.Speaker.tone(880, 45, 1, true);
            xSemaphoreGive(s_spk_mux);
        }
    }
}

void radar_engine_start() {
    init_fft_and_plans();
    s_mux = xSemaphoreCreateMutex();
    s_spk_mux = xSemaphoreCreateMutex();
    s_snap.link = RLINK_WAITING;
    s_snap.mode = s_req_mode;
    s_snap.band_idx = s_req_band_idx;
    s_snap.band_lo_hz = kRadarBands[s_req_band_idx].lo_hz;
    s_snap.band_hi_hz = kRadarBands[s_req_band_idx].hi_hz;
    s_snap.ppm_center_hz = s_req_ppm_center;
    s_snap.gain_auto = s_req_gain_auto;
    s_snap.gain_tenth_db = s_cur_gain_val;
    s_snap.ping_enabled = s_req_ping;
    snprintf(s_snap.status_text, sizeof(s_snap.status_text), "Starting USB Host...");
    for (int i = 0; i < MINI_SPEC_BINS; i++) s_snap.mini_spec[i] = -90.0f;
    M5.Speaker.setVolume(s_audio_vol);
    xTaskCreatePinnedToCore(radar_worker_task, "qradar", 16384, nullptr, 4, nullptr, 1);
}

void radar_set_mode(RadarMode m) {
    if (m >= RADAR_MODE_COUNT) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_mode = m;
    s_req_listen = false;
    s_req_paused = false;
    s_snap.paused = false;
    xSemaphoreGive(s_mux);
}

void radar_select_band(int idx, bool ppm_lock) {
    if (idx < 0 || idx >= NUM_RADAR_BANDS) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_band_idx = idx;
    s_req_ppm_center = kRadarBands[idx].ppm_center_hz;
    s_req_mode = ppm_lock ? RADAR_PPM : RADAR_BAND;
    s_req_listen = false;
    s_req_paused = false;
    s_snap.paused = false;
    xSemaphoreGive(s_mux);
}

void radar_set_custom_ppm_freq(uint32_t center_hz) {
    uint32_t hz = std::clamp<uint32_t>(center_hz, 500000u, 1765000000u);
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_ppm_center = hz;
    s_req_mode = RADAR_PPM;
    s_req_listen = false;
    s_req_paused = false;
    s_snap.paused = false;
    xSemaphoreGive(s_mux);
}

void radar_set_gain_auto(bool en) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_gain_auto = en;
    xSemaphoreGive(s_mux);
}

void radar_set_gain_tenth_db(int tenth_db) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    int cnt = (s_gain_count > 0) ? (int)s_gain_count
                                 : (int)(sizeof(kDefaultGains) / sizeof(kDefaultGains[0]));
    const int *arr = (s_gain_count > 0) ? s_gains : kDefaultGains;
    int best = 0, best_d = 100000;
    for (int i = 0; i < cnt; i++) {
        int d = abs(arr[i] - tenth_db);
        if (d < best_d) { best_d = d; best = i; }
    }
    s_req_gain_auto = false;
    s_req_gain_idx = best;
    s_snap.gain_auto = false;
    s_snap.gain_tenth_db = arr[best];
    xSemaphoreGive(s_mux);
}

void radar_set_ping(bool en) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_ping = en;
    s_snap.ping_enabled = en;
    xSemaphoreGive(s_mux);
}

void radar_set_listen(bool en, uint32_t freq_hz) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_listen = en;
    if (en) { s_req_paused = false; s_snap.paused = false; }
    if (freq_hz >= 24000u && freq_hz <= 1766000000u) s_req_listen_hz = freq_hz;
    s_snap.listening = en;
    s_snap.listen_freq_hz = s_req_listen_hz;
    xSemaphoreGive(s_mux);
    if (!en && s_spk_mux && xSemaphoreTake(s_spk_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
        M5.Speaker.stop(0);
        xSemaphoreGive(s_spk_mux);
    }
}

void radar_set_paused(bool en) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_req_paused = en;
    s_snap.paused = en;
    if (en) { s_req_listen = false; s_snap.listening = false; }
    xSemaphoreGive(s_mux);
    if (en && s_spk_mux && xSemaphoreTake(s_spk_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
        M5.Speaker.stop(0);
        xSemaphoreGive(s_spk_mux);
    }
}

void radar_set_volume(uint8_t vol_0_255) {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_audio_vol = vol_0_255;
    xSemaphoreGive(s_mux);
    if (s_spk_mux && xSemaphoreTake(s_spk_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
        M5.Speaker.setVolume(vol_0_255);
        xSemaphoreGive(s_spk_mux);
    }
}

void radar_clear_emitters() {
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_clear_req = true;
    xSemaphoreGive(s_mux);
}

void radar_get_snapshot(RadarSnapshot *out) {
    if (!out) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_snap;
    xSemaphoreGive(s_mux);
}
