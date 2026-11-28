#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static constexpr int RADAR_FFT_SIZE  = 2048;  // @ 2.048 MSPS -> 1.000 kHz/bin exact!
static constexpr int MAX_EMITTERS    = 64;
static constexpr int SPARK_LEN       = 32;
static constexpr int MINI_SPEC_BINS  = 128;

enum RadarMode : uint8_t {
    RADAR_SMART = 0,  // Fast multi-band full-spectrum sweep (~3s pass)
    RADAR_FULL,       // Full continuous 24 MHz - 1766 MHz sweep
    RADAR_BAND,       // Dedicated sweep of one selected band (360 deg zoomed to band!)
    RADAR_PPM,        // Single-slice 25 Hz crystal CFO lock (any preset or custom MHz!)
    RADAR_MODE_COUNT
};

enum EmitterSort : uint8_t {
    SORT_POWER = 0,
    SORT_NEWEST,
    SORT_DRIFT,
    SORT_FREQ,
    SORT_COUNT
};

enum EmitterFlags : uint8_t {
    EFLAG_NONE  = 0,
    EFLAG_NEW   = 1 << 0,
    EFLAG_DRIFT = 1 << 1,
    EFLAG_BURST = 1 << 2
};

enum ServiceCat : uint8_t {
    SVC_FM = 0,
    SVC_AIR,
    SVC_NOAA,
    SVC_HAM,
    SVC_ISM,
    SVC_FRS,
    SVC_UHF,
    SVC_CELL,
    SVC_ADSB,
    SVC_LBAND,
    SVC_HF,
    SVC_UNK
};

struct Emitter {
    uint32_t   id;
    double     freq_hz;          // Latest parabolic-refined frequency (Hz)
    double     base_freq_hz;     // Initial baseline frequency for self-referenced drift
    double     nominal_hz;       // Nearest standard channel raster (Hz)
    float      cfo_ppm;          // Latest crystal offset vs nominal raster (ppm)
    float      avg_ppm;          // Smoothed crystal offset (ppm)
    float      jitter_ppm;       // Mean consecutive |delta ppm|
    float      max_drift_ppm;    // Peak excursion from baseline (ppm)
    float      power_db;         // Latest peak power (dBFS)
    float      peak_power_db;    // Max observed power (dBFS)
    float      snr_db;           // SNR above local slice floor
    uint16_t   bw_khz;           // Estimated -10 dB occupied bandwidth (kHz)
    uint32_t   hits;             // Number of detections
    uint32_t   first_seen_ms;
    uint32_t   last_seen_ms;
    ServiceCat svc;
    uint8_t    flags;
    float      ppm_hist[SPARK_LEN];
    uint8_t    hist_count;
    uint8_t    hist_head;
};

struct RadarBandDef {
    const char *name;
    const char *range_str;
    uint32_t    lo_hz;
    uint32_t    hi_hz;
    uint32_t    ppm_center_hz;
    ServiceCat  svc;
};

static constexpr int NUM_RADAR_BANDS = 12;
extern const RadarBandDef kRadarBands[NUM_RADAR_BANDS];

enum RadarLinkState : uint8_t {
    RLINK_WAITING = 0,
    RLINK_STARTING,
    RLINK_RUNNING,
    RLINK_ERROR
};

struct RadarSnapshot {
    RadarLinkState link;
    RadarMode      mode;
    int            band_idx;
    uint32_t       band_lo_hz;
    uint32_t       band_hi_hz;
    uint32_t       ppm_center_hz;
    bool           listening;
    bool           paused;
    uint32_t       listen_freq_hz;
    uint32_t       cur_freq_hz;
    float          sweep_angle_deg;
    float          pass_progress;
    uint32_t       pass_count;
    bool           gain_auto;
    int            gain_tenth_db;
    bool           ping_enabled;
    float          slice_floor_db;
    char           dongle_name[40];
    char           status_text[96];
    int            emitter_count;
    int            new_count;
    int            alert_count;
    Emitter        emitters[MAX_EMITTERS];
    float          mini_spec[MINI_SPEC_BINS];
};

const char *service_name(ServiceCat c);

void radar_usb_power_init();
void radar_usb_power_off();
void radar_usb_power_poll();
void radar_engine_start();

void radar_set_mode(RadarMode m);
void radar_select_band(int idx, bool ppm_lock);
void radar_set_custom_ppm_freq(uint32_t center_hz);
void radar_set_gain_auto(bool en);
void radar_set_gain_tenth_db(int tenth_db);
void radar_set_ping(bool en);
void radar_set_listen(bool en, uint32_t freq_hz);
void radar_set_paused(bool en);
void radar_set_volume(uint8_t vol_0_255);
void radar_clear_emitters();

void radar_get_snapshot(RadarSnapshot *out);
