#include "ui.h"

#include <M5Unified.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <vector>

#include "esp_app_format.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "kbd.h"
#include "nvs.h"
#include "radar_engine.h"

namespace {

constexpr int W = 1280;
constexpr int H = 720;

constexpr int HDR_H   = 68;
constexpr int BODY_Y  = 70;
constexpr int BODY_H  = 564;
constexpr int SCOPE_W = 568;
constexpr int PANEL_X = 572;
constexpr int PANEL_W = W - PANEL_X;
constexpr int CTRL_Y  = 636;
constexpr int CTRL_H  = H - CTRL_Y;

constexpr float kPi = 3.14159265358979323846f;

inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return M5.Display.color565(r, g, b); }

struct Colors {
    uint16_t bg, hdr, panel, border, dim, txt, cyan, green, emerald, amber, red, magenta, gold, blue;
} C;

M5Canvas s_hdr(&M5.Display);
M5Canvas s_scope(&M5.Display);
M5Canvas s_panel(&M5.Display);
M5Canvas s_ctrl(&M5.Display);

RadarSnapshot s_snap = {};
std::vector<int> s_sorted;
uint32_t s_sel_id = 0;
int s_scroll = 0;
EmitterSort s_sort = SORT_POWER;
uint8_t s_rot = 3;

static const int kGainPresets[5] = {328, 421, 496, -1, 197};
int s_gain_idx = 0;
uint8_t s_vol = 170;

bool s_was_touch = false;
bool s_ctrl_dirty = true;
uint32_t s_last_draw_ms = 0;

// ---- Visual Band Picker & Custom MHz Modal ----
bool s_picker_open = false;
bool s_picker_ppm  = false;   // false = BAND SWEEP (zoomed 360 deg), true = PPM LOCK (25 Hz CFO)
int  s_picker_cur  = 6;       // keyboard cursor 0..11
bool s_picker_dirty = true;
char s_custom_mhz[14] = "";   // optional custom frequency typing inside picker!

// ---- Power / Launcher Exit Modal ----
bool s_pwr_open = false;
bool s_pwr_dirty = true;

inline uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

uint16_t service_color(ServiceCat c) {
    switch (c) {
        case SVC_FM:    return C.cyan;
        case SVC_AIR:   return rgb(92, 188, 255);
        case SVC_NOAA:  return C.green;
        case SVC_HAM:   return rgb(110, 240, 170);
        case SVC_ISM:   return C.emerald;
        case SVC_FRS:   return C.gold;
        case SVC_UHF:   return rgb(180, 220, 255);
        case SVC_CELL:  return C.magenta;
        case SVC_ADSB:  return C.amber;
        case SVC_LBAND: return rgb(195, 130, 255);
        case SVC_HF:    return rgb(255, 152, 72);
        default:        return C.txt;
    }
}

void emitter_to_polar(const Emitter &e, float *out_deg, float *out_rad_frac) {
    if (s_snap.mode == RADAR_PPM) {
        float c = std::clamp(e.avg_ppm, -40.0f, 40.0f);
        float a = (c / 40.0f) * 165.0f;
        if (a < 0) a += 360.0f;
        *out_deg = a;
    } else if (s_snap.mode == RADAR_BAND && s_snap.band_hi_hz > s_snap.band_lo_hz) {
        double u = (e.freq_hz - (double)s_snap.band_lo_hz) /
                   ((double)s_snap.band_hi_hz - (double)s_snap.band_lo_hz);
        *out_deg = (float)(std::clamp(u, 0.0, 1.0) * 360.0);
    } else {
        double f = std::clamp(e.freq_hz, 24e6, 1766e6);
        double u = (log(f) - log(24e6)) / (log(1766e6) - log(24e6));
        *out_deg = (float)(u * 360.0);
    }
    float norm = std::clamp((-e.power_db - 15.0f) / 65.0f, 0.0f, 1.0f);
    *out_rad_frac = 0.14f + norm * 0.80f;
}

void rebuild_sorted_list() {
    s_sorted.clear();
    for (int i = 0; i < s_snap.emitter_count; i++) s_sorted.push_back(i);
    std::sort(s_sorted.begin(), s_sorted.end(), [](int ia, int ib) {
        const Emitter &a = s_snap.emitters[ia];
        const Emitter &b = s_snap.emitters[ib];
        switch (s_sort) {
            case SORT_POWER:  return a.power_db > b.power_db;
            case SORT_NEWEST: return a.first_seen_ms > b.first_seen_ms;
            case SORT_DRIFT:  return a.max_drift_ppm > b.max_drift_ppm;
            case SORT_FREQ:   return a.freq_hz < b.freq_hz;
            default:          return a.power_db > b.power_db;
        }
    });
    bool found = false;
    for (int idx : s_sorted) {
        if (s_snap.emitters[idx].id == s_sel_id) { found = true; break; }
    }
    if (!found && !s_sorted.empty()) s_sel_id = s_snap.emitters[s_sorted[0]].id;
    if (s_sorted.empty()) s_sel_id = 0;
}

const Emitter *get_selected_emitter() {
    for (int i = 0; i < s_snap.emitter_count; i++) {
        if (s_snap.emitters[i].id == s_sel_id) return &s_snap.emitters[i];
    }
    return nullptr;
}

void draw_header() {
    s_hdr.fillSprite(C.hdr);
    s_hdr.drawFastHLine(0, HDR_H - 1, W, C.border);

    s_hdr.setFont(&fonts::FreeSansBold18pt7b);
    s_hdr.setTextDatum(textdatum_t::middle_left);
    s_hdr.setTextColor(C.emerald);
    s_hdr.drawString("QUARTZ RADAR", 14, 24);

    char sub[56];
    if (s_snap.paused) {
        snprintf(sub, sizeof(sub), "STOPPED / FROZEN  (%d EMITTERS)", s_snap.emitter_count);
    } else if (s_snap.listening) {
        snprintf(sub, sizeof(sub), "LOCKED AUDIO  %.4f MHz", s_snap.listen_freq_hz / 1e6);
    } else if (s_snap.mode == RADAR_SMART) {
        snprintf(sub, sizeof(sub), "SMART MULTI-BAND  |  PASS #%lu", (unsigned long)s_snap.pass_count);
    } else if (s_snap.mode == RADAR_FULL) {
        snprintf(sub, sizeof(sub), "FULL 24-1766 MHz  |  PASS #%lu", (unsigned long)s_snap.pass_count);
    } else if (s_snap.mode == RADAR_BAND) {
        snprintf(sub, sizeof(sub), "BAND: %s (%s)  P%lu",
                 kRadarBands[s_snap.band_idx].name, kRadarBands[s_snap.band_idx].range_str,
                 (unsigned long)s_snap.pass_count);
    } else {
        snprintf(sub, sizeof(sub), "PPM LOCK  |  %.3f MHz", s_snap.ppm_center_hz / 1e6);
    }
    s_hdr.setFont(&fonts::FreeSans9pt7b);
    s_hdr.setTextColor(s_snap.paused ? C.red : (s_snap.listening ? C.gold : C.cyan));
    s_hdr.drawString(sub, 14, 52);

    // Center live sweep frequency pill (tap to open Band Picker!)
    int cx = 344;
    s_hdr.fillRoundRect(cx, 8, 340, 52, 10, C.bg);
    s_hdr.drawRoundRect(cx, 8, 340, 52, 10, s_picker_open ? C.gold : C.border);
    char fbuf[32];
    if (s_snap.link == RLINK_RUNNING) {
        snprintf(fbuf, sizeof(fbuf), "%.3f MHz", s_snap.cur_freq_hz / 1e6);
    } else {
        snprintf(fbuf, sizeof(fbuf), "%s", s_snap.link == RLINK_STARTING ? "STARTING..." : "WAITING USB");
    }
    s_hdr.setFont(&fonts::FreeSansBold18pt7b);
    s_hdr.setTextDatum(textdatum_t::middle_center);
    s_hdr.setTextColor(s_snap.link == RLINK_RUNNING ? C.txt : C.amber);
    s_hdr.drawString(fbuf, cx + 170, 28);

    int pw = (int)(std::clamp(s_snap.pass_progress, 0.0f, 1.0f) * 320.0f);
    s_hdr.fillRect(cx + 10, 52, 320, 4, rgb(18, 30, 50));
    if (pw > 0) s_hdr.fillRect(cx + 10, 52, pw, 4, C.emerald);

    // Emitter counter + dongle + battery
    int ix = 702;
    s_hdr.setFont(&fonts::FreeSansBold12pt7b);
    s_hdr.setTextDatum(textdatum_t::middle_left);
    char cbuf[48];
    snprintf(cbuf, sizeof(cbuf), "%d EMIT", s_snap.emitter_count);
    s_hdr.setTextColor(C.txt);
    s_hdr.drawString(cbuf, ix, 22);

    if (s_snap.new_count > 0) {
        snprintf(cbuf, sizeof(cbuf), "%d NEW", s_snap.new_count);
        s_hdr.setTextColor(C.gold);
        s_hdr.drawString(cbuf, ix + 110, 22);
    }
    if (s_snap.alert_count > 0) {
        snprintf(cbuf, sizeof(cbuf), "%d DRF!", s_snap.alert_count);
        s_hdr.setTextColor(C.red);
        s_hdr.drawString(cbuf, ix + 204, 22);
    }

    int bat = M5.Power.getBatteryLevel();
    snprintf(cbuf, sizeof(cbuf), "%s   BAT %d%%",
             s_snap.dongle_name[0] ? s_snap.dongle_name : "NO DONGLE", bat);
    s_hdr.setFont(&fonts::FreeSans9pt7b);
    s_hdr.setTextColor(s_snap.link == RLINK_RUNNING ? C.dim : C.amber);
    s_hdr.drawString(cbuf, ix, 50);

    // ROT 180 button (950..1016) + OFF/EXIT button (1024..1094)
    s_hdr.fillRoundRect(950, 10, 66, 48, 10, C.panel);
    s_hdr.drawRoundRect(950, 10, 66, 48, 10, C.border);
    s_hdr.setFont(&fonts::FreeSansBold9pt7b);
    s_hdr.setTextDatum(textdatum_t::middle_center);
    s_hdr.setTextColor(C.cyan);
    s_hdr.drawString("ROT", 983, 34);

    s_hdr.fillRoundRect(1024, 10, 70, 48, 10, s_pwr_open ? C.amber : C.red);
    s_hdr.drawRoundRect(1024, 10, 70, 48, 10, C.amber);
    s_hdr.setTextColor(s_pwr_open ? C.bg : C.txt);
    s_hdr.drawString("OFF", 1059, 34);

    // Giant LISTEN / RESUME button
    uint16_t lfill = s_snap.listening ? C.emerald : C.blue;
    uint16_t lfg   = s_snap.listening ? C.bg : C.txt;
    s_hdr.fillRoundRect(1104, 10, 164, 48, 10, lfill);
    s_hdr.drawRoundRect(1104, 10, 164, 48, 10, s_snap.listening ? C.gold : C.cyan);
    s_hdr.setFont(&fonts::FreeSansBold12pt7b);
    s_hdr.setTextColor(lfg);
    s_hdr.drawString(s_snap.listening ? "RESUME" : "LISTEN", 1186, 34);

    s_hdr.pushSprite(0, 0);
}

void draw_polar_scope() {
    s_scope.fillSprite(C.bg);
    const int cx = SCOPE_W / 2;
    const int cy = BODY_H / 2;
    const int max_r = 244;

    s_scope.fillCircle(cx, cy, max_r, rgb(4, 17, 16));
    for (int k = 1; k <= 4; k++) {
        int r = (max_r * k) / 4;
        s_scope.drawCircle(cx, cy, r, k == 4 ? rgb(28, 118, 92) : rgb(14, 64, 52));
    }
    for (int a = 0; a < 360; a += 30) {
        float rad = (a - 90.0f) * (kPi / 180.0f);
        s_scope.drawLine(cx, cy, cx + (int)(cosf(rad) * max_r),
                         cy + (int)(sinf(rad) * max_r), rgb(10, 46, 38));
    }

    if (s_snap.link == RLINK_RUNNING && !s_snap.listening && !s_snap.paused) {
        float sw = s_snap.sweep_angle_deg;
        for (int t = 0; t < 20; t++) {
            float rad = (sw - t * 1.4f - 90.0f) * (kPi / 180.0f);
            uint8_t g = (uint8_t)(220 - t * 10);
            uint8_t b = (uint8_t)(120 - t * 5);
            s_scope.drawLine(cx, cy, cx + (int)(cosf(rad) * max_r),
                             cy + (int)(sinf(rad) * max_r), rgb(0, g, b));
        }
    }

    // Perimeter scale labels dynamically matched to SMART/FULL, BAND, or PPM mode!
    s_scope.setFont(&fonts::Font0);
    s_scope.setTextDatum(textdatum_t::middle_center);
    s_scope.setTextColor(C.emerald);
    if (s_snap.mode == RADAR_PPM) {
        struct PpmTick { const char *lbl; float deg; };
        static const PpmTick kTicks[] = {
            {"0 ppm", 0}, {"+10p", 41}, {"+20p", 82}, {"+30p", 124},
            {"+/-40p", 180}, {"-30p", 236}, {"-20p", 278}, {"-10p", 319}
        };
        for (const auto &tk : kTicks) {
            float rad = (tk.deg - 90.0f) * (kPi / 180.0f);
            s_scope.drawString(tk.lbl, cx + (int)(cosf(rad) * (max_r + 18)),
                               cy + (int)(sinf(rad) * (max_r + 14)));
        }
    } else if (s_snap.mode == RADAR_BAND && s_snap.band_hi_hz > s_snap.band_lo_hz) {
        // 8 evenly-spaced exact MHz ticks for the selected band!
        for (int k = 0; k < 8; k++) {
            double f = s_snap.band_lo_hz + ((double)(s_snap.band_hi_hz - s_snap.band_lo_hz) * k) / 8.0;
            float rad = (k * 45.0f - 90.0f) * (kPi / 180.0f);
            char lbl[14];
            if (s_snap.band_hi_hz - s_snap.band_lo_hz < 4000000u) snprintf(lbl, sizeof(lbl), "%.2fM", f / 1e6);
            else snprintf(lbl, sizeof(lbl), "%.1fM", f / 1e6);
            s_scope.drawString(lbl, cx + (int)(cosf(rad) * (max_r + 22)),
                               cy + (int)(sinf(rad) * (max_r + 14)));
        }
    } else {
        struct FreqTick { const char *lbl; double hz; };
        static const FreqTick kTicks[] = {
            {"24M", 24e6}, {"88M", 88e6}, {"162M", 162e6}, {"315M", 315e6},
            {"433M", 433.92e6}, {"700M", 700e6}, {"915M", 915e6}, {"1.3G", 1300e6}
        };
        for (const auto &tk : kTicks) {
            double u = (log(tk.hz) - log(24e6)) / (log(1766e6) - log(24e6));
            float rad = (float)(u * 360.0 - 90.0) * (kPi / 180.0f);
            s_scope.drawString(tk.lbl, cx + (int)(cosf(rad) * (max_r + 20)),
                               cy + (int)(sinf(rad) * (max_r + 14)));
        }
    }

    s_scope.setTextColor(rgb(42, 128, 102));
    s_scope.drawString("-25", cx + 22, cy - max_r / 4);
    s_scope.drawString("-45", cx + 22, cy - max_r / 2);
    s_scope.drawString("-65", cx + 22, cy - (max_r * 3) / 4);

    uint32_t t = now_ms();
    for (int i = 0; i < s_snap.emitter_count; i++) {
        const Emitter &e = s_snap.emitters[i];
        float deg = 0, rf = 0.5f;
        emitter_to_polar(e, &deg, &rf);
        float rad = (deg - 90.0f) * (kPi / 180.0f);
        int px = cx + (int)(cosf(rad) * (rf * max_r));
        int py = cy + (int)(sinf(rad) * (rf * max_r));

        bool sel = (e.id == s_sel_id);
        uint16_t col = service_color(e.svc);
        if (e.flags & EFLAG_DRIFT) col = C.red;
        else if (e.flags & EFLAG_NEW) col = C.gold;

        int br = (e.power_db > -35.0f) ? 7 : ((e.power_db > -55.0f) ? 5 : 4);
        s_scope.fillCircle(px, py, br, col);

        if (e.flags & EFLAG_NEW) {
            int pulse = 10 + (int)((t / 120u) % 6u);
            s_scope.drawCircle(px, py, pulse, C.gold);
        } else if (e.flags & EFLAG_DRIFT) {
            s_scope.drawCircle(px, py, br + 4, C.red);
        }

        if (sel) {
            s_scope.drawCircle(px, py, 14, C.txt);
            s_scope.drawCircle(px, py, 15, C.gold);
            s_scope.drawFastHLine(px - 20, py, 8, C.gold);
            s_scope.drawFastHLine(px + 13, py, 8, C.gold);
            s_scope.drawFastVLine(px, py - 20, 8, C.gold);
            s_scope.drawFastVLine(px, py + 13, 8, C.gold);

            char tag[24];
            snprintf(tag, sizeof(tag), "%.3fM", e.freq_hz / 1e6);
            s_scope.setFont(&fonts::Font0);
            s_scope.setTextDatum(textdatum_t::middle_left);
            s_scope.setTextColor(C.gold);
            int tx = (px > cx + 120) ? px - 56 : px + 18;
            s_scope.drawString(tag, tx, py - 4);
        }
    }

    s_scope.fillCircle(cx, cy, 4, C.emerald);

    if (s_snap.link != RLINK_RUNNING) {
        s_scope.fillRoundRect(cx - 210, cy - 26, 420, 52, 12, rgb(22, 30, 52));
        s_scope.drawRoundRect(cx - 210, cy - 26, 420, 52, 12, C.amber);
        s_scope.setFont(&fonts::FreeSansBold9pt7b);
        s_scope.setTextDatum(textdatum_t::middle_center);
        s_scope.setTextColor(C.amber);
        s_scope.drawString(s_snap.status_text, cx, cy);
    }

    s_scope.pushSprite(0, BODY_Y);
}

void draw_forensic_panel() {
    s_panel.fillSprite(C.bg);

    const int tw = PANEL_W - 12;
    const int th = 342;
    s_panel.fillRoundRect(0, 6, tw, th, 12, C.panel);
    s_panel.drawRoundRect(0, 6, tw, th, 12, C.border);

    s_panel.setFont(&fonts::FreeSansBold9pt7b);
    s_panel.setTextDatum(textdatum_t::middle_left);
    s_panel.setTextColor(C.cyan);
    s_panel.drawString("FREQ (MHz)", 14,  26);
    s_panel.drawString("SVC",        162, 26);
    s_panel.drawString("CFO",        236, 26);
    s_panel.drawString("BW",         344, 26);
    s_panel.drawString("PWR",        414, 26);
    s_panel.drawString("HITS",       496, 26);
    s_panel.drawString("FLAGS",      568, 26);
    s_panel.drawFastHLine(8, 40, tw - 16, C.border);

    const int max_vis = 9;
    if (s_scroll > (int)s_sorted.size() - max_vis) s_scroll = std::max(0, (int)s_sorted.size() - max_vis);

    if (s_sorted.empty()) {
        s_panel.setFont(&fonts::FreeSansBold12pt7b);
        s_panel.setTextDatum(textdatum_t::middle_center);
        s_panel.setTextColor(C.dim);
        s_panel.drawString("Sweeping RF spectrum for crystal emitters...", tw / 2, 190);
    } else {
        s_panel.setFont(&fonts::FreeSans9pt7b);
        for (int r = 0; r < max_vis && (s_scroll + r) < (int)s_sorted.size(); r++) {
            const Emitter &e = s_snap.emitters[s_sorted[s_scroll + r]];
            int ry = 58 + r * 32;
            bool sel = (e.id == s_sel_id);
            if (sel) {
                s_panel.fillRoundRect(6, ry - 14, tw - 12, 28, 6, rgb(18, 52, 72));
                s_panel.drawRoundRect(6, ry - 14, tw - 12, 28, 6, C.gold);
            }
            s_panel.setTextDatum(textdatum_t::middle_left);
            char buf[24];

            snprintf(buf, sizeof(buf), "%.4f", e.freq_hz / 1e6);
            s_panel.setTextColor(sel ? C.gold : C.txt);
            s_panel.drawString(buf, 14, ry);

            s_panel.setTextColor(service_color(e.svc));
            s_panel.drawString(service_name(e.svc), 162, ry);

            snprintf(buf, sizeof(buf), "%+.1fp", e.avg_ppm);
            s_panel.setTextColor(fabsf(e.avg_ppm) > 15.0f ? C.amber : C.emerald);
            s_panel.drawString(buf, 236, ry);

            snprintf(buf, sizeof(buf), "%uk", (unsigned)e.bw_khz);
            s_panel.setTextColor(C.dim);
            s_panel.drawString(buf, 344, ry);

            snprintf(buf, sizeof(buf), "%.0fdB", e.power_db);
            s_panel.setTextColor(e.power_db > -35.0f ? C.gold : C.txt);
            s_panel.drawString(buf, 414, ry);

            snprintf(buf, sizeof(buf), "%lu", (unsigned long)e.hits);
            s_panel.setTextColor(C.cyan);
            s_panel.drawString(buf, 496, ry);

            char flg[16] = "OK";
            uint16_t fc = C.emerald;
            if (e.flags & EFLAG_DRIFT) { snprintf(flg, sizeof(flg), "DRF!"); fc = C.red; }
            else if (e.flags & EFLAG_NEW) { snprintf(flg, sizeof(flg), "NEW"); fc = C.gold; }
            else if (e.flags & EFLAG_BURST) { snprintf(flg, sizeof(flg), "BST"); fc = C.amber; }
            s_panel.setTextColor(fc);
            s_panel.drawString(flg, 568, ry);
        }
    }

    // Bottom Forensic Crystal Card
    const int cy0 = 356, ch = 202;
    s_panel.fillRoundRect(0, cy0, tw, ch, 12, C.panel);
    s_panel.drawRoundRect(0, cy0, tw, ch, 12, C.border);

    const Emitter *sel = get_selected_emitter();
    if (sel) {
        char head[96];
        snprintf(head, sizeof(head), "%.4f MHz  [%s]   CFO:%+.1fp   JIT:%.1fp   MAX:%.1fp   BW:%uk",
                 sel->freq_hz / 1e6, service_name(sel->svc),
                 sel->avg_ppm, sel->jitter_ppm, sel->max_drift_ppm, (unsigned)sel->bw_khz);
        s_panel.setFont(&fonts::FreeSansBold9pt7b);
        s_panel.setTextDatum(textdatum_t::middle_left);
        s_panel.setTextColor(C.gold);
        s_panel.drawString(head, 14, cy0 + 22);
    } else {
        s_panel.setFont(&fonts::FreeSansBold9pt7b);
        s_panel.setTextDatum(textdatum_t::middle_left);
        s_panel.setTextColor(C.dim);
        s_panel.drawString("Tap any radar blip or target row to inspect its crystal signature", 14, cy0 + 22);
    }

    const int sx = 12, sy = cy0 + 42, sw = 332, sh = 148;
    s_panel.fillRoundRect(sx, sy, sw, sh, 8, C.bg);
    s_panel.drawRoundRect(sx, sy, sw, sh, 8, rgb(28, 46, 76));
    s_panel.drawFastHLine(sx + 4, sy + sh / 2, sw - 8, rgb(24, 58, 52));
    s_panel.setFont(&fonts::Font0);
    s_panel.setTextDatum(textdatum_t::top_left);
    s_panel.setTextColor(C.dim);
    s_panel.drawString("CRYSTAL DRIFT SPARKLINE (+/-10 ppm)", sx + 8, sy + 6);

    if (sel && sel->hist_count > 1) {
        int n = sel->hist_count;
        int start = (sel->hist_head + SPARK_LEN - n) % SPARK_LEN;
        int prev_x = 0, prev_y = 0;
        for (int i = 0; i < n; i++) {
            float v = sel->ppm_hist[(start + i) % SPARK_LEN];
            int px = sx + 12 + (i * (sw - 24)) / (SPARK_LEN - 1);
            int py = sy + sh / 2 - (int)(std::clamp(v / 10.0f, -1.0f, 1.0f) * (sh / 2 - 20));
            uint16_t pc = (fabsf(v) > 3.5f) ? C.red : ((fabsf(v) > 1.5f) ? C.amber : C.emerald);
            if (i > 0) s_panel.drawLine(prev_x, prev_y, px, py, pc);
            s_panel.fillCircle(px, py, 3, pc);
            prev_x = px; prev_y = py;
        }
    }

    const int mx = 354, my = cy0 + 42, mw = 330, mh = 148;
    s_panel.fillRoundRect(mx, my, mw, mh, 8, C.bg);
    s_panel.drawRoundRect(mx, my, mw, mh, 8, rgb(28, 46, 76));
    s_panel.drawFastVLine(mx + mw / 2, my + 2, mh - 4, rgb(64, 24, 34));
    s_panel.setFont(&fonts::Font0);
    s_panel.setTextDatum(textdatum_t::top_left);
    s_panel.setTextColor(C.dim);
    s_panel.drawString(s_snap.listening ? "LIVE LOCKED SPECTRUM" : "LIVE SLICE SPECTRUM", mx + 8, my + 6);

    float lo = std::max(-94.0f, s_snap.slice_floor_db - 4.0f);
    int prev_mx = mx + 4, prev_my = my + mh - 4;
    for (int i = 0; i < MINI_SPEC_BINS; i++) {
        int px = mx + 4 + (i * (mw - 8)) / (MINI_SPEC_BINS - 1);
        float frac = std::clamp((s_snap.mini_spec[i] - lo) / 52.0f, 0.0f, 1.0f);
        int py = my + mh - 6 - (int)(frac * (mh - 26));
        if (py < my + mh - 6) s_panel.drawFastVLine(px, py, my + mh - 6 - py, rgb(12, 62, 86));
        if (i > 0) s_panel.drawLine(prev_mx, prev_my, px, py, C.cyan);
        prev_mx = px; prev_my = py;
    }

    s_panel.pushSprite(PANEL_X, BODY_Y);
}

void draw_controls() {
    s_ctrl.fillSprite(C.hdr);
    s_ctrl.drawFastHLine(0, 0, W, C.border);

    static const char *const kSortNames[SORT_COUNT] = {"PWR", "NEW", "DRF", "FRQ"};
    char labels[9][22];
    snprintf(labels[0], sizeof(labels[0]), "SMART");
    snprintf(labels[1], sizeof(labels[1]), "FULL 1.7G");
    snprintf(labels[2], sizeof(labels[2]), "BANDS...");
    snprintf(labels[3], sizeof(labels[3]), "%s",
             s_snap.mode == RADAR_PPM ? "PPM LOCK" : kRadarBands[s_snap.band_idx].name);
    snprintf(labels[4], sizeof(labels[4]), "SORT %s", kSortNames[s_sort]);
    if (s_snap.gain_auto) snprintf(labels[5], sizeof(labels[5]), "GAIN AUTO");
    else snprintf(labels[5], sizeof(labels[5]), "G %d dB", s_snap.gain_tenth_db / 10);
    snprintf(labels[6], sizeof(labels[6]), "%s", s_snap.paused ? "START" : "STOP");
    snprintf(labels[7], sizeof(labels[7]), "PING %s", s_snap.ping_enabled ? "ON" : "OFF");
    snprintf(labels[8], sizeof(labels[8]), "CLEAR");

    const int n = 9, pad = 10, gap = 8;
    const int bw = (W - 2 * pad - (n - 1) * gap) / n;
    s_ctrl.setFont(&fonts::FreeSansBold9pt7b);
    s_ctrl.setTextDatum(textdatum_t::middle_center);

    for (int i = 0; i < n; i++) {
        int x = pad + i * (bw + gap);
        uint16_t fill = C.panel, bdr = C.border, fg = C.txt;
        if ((i == 0 && s_snap.mode == RADAR_SMART) ||
            (i == 1 && s_snap.mode == RADAR_FULL) ||
            (i == 2 && s_picker_open) ||
            (i == 3 && (s_snap.mode == RADAR_BAND || s_snap.mode == RADAR_PPM))) {
            fill = C.emerald; fg = C.bg; bdr = C.gold;
        } else if (i == 2) {
            fill = C.blue; fg = C.txt; bdr = C.cyan;
        } else if (i == 6) {
            fill = s_snap.paused ? C.emerald : C.red;
            fg   = s_snap.paused ? C.bg : C.txt;
            bdr  = s_snap.paused ? C.gold : C.amber;
        } else if (i == 7 && s_snap.ping_enabled) {
            fg = C.cyan;
        } else if (i == 8) {
            fg = C.amber;
        }
        s_ctrl.fillRoundRect(x, 10, bw, 64, 10, fill);
        s_ctrl.drawRoundRect(x, 10, bw, 64, 10, bdr);
        s_ctrl.setTextColor(fg);
        s_ctrl.drawString(labels[i], x + bw / 2, 42);
    }

    s_ctrl.pushSprite(0, CTRL_Y);
}

// ---- Visual 12-Band + Mode + Custom MHz Picker Modal (980 x 510) ----
constexpr int PK_W = 980, PK_H = 510;
constexpr int PK_X = (W - PK_W) / 2;
constexpr int PK_Y = BODY_Y + (BODY_H - PK_H) / 2;

void draw_band_picker() {
    M5.Display.fillRoundRect(PK_X, PK_Y, PK_W, PK_H, 16, rgb(11, 17, 34));
    M5.Display.drawRoundRect(PK_X, PK_Y, PK_W, PK_H, 16, C.cyan);
    M5.Display.drawRoundRect(PK_X + 1, PK_Y + 1, PK_W - 2, PK_H - 2, 15, C.cyan);

    // Header row inside modal: Title + [BAND SWEEP | PPM LOCK] toggle + [CLOSE]
    M5.Display.setFont(&fonts::FreeSansBold12pt7b);
    M5.Display.setTextDatum(textdatum_t::middle_left);
    M5.Display.setTextColor(C.emerald);
    M5.Display.drawString("SELECT RADAR BAND", PK_X + 22, PK_Y + 34);

    // Mode switch pills: BAND SWEEP (zoomed 360 deg) vs PPM LOCK (25 Hz CFO)
    int t1x = PK_X + 350, t2x = PK_X + 540, ty = PK_Y + 12, tw = 180, th = 44;
    M5.Display.fillRoundRect(t1x, ty, tw, th, 10, !s_picker_ppm ? C.emerald : C.panel);
    M5.Display.drawRoundRect(t1x, ty, tw, th, 10, !s_picker_ppm ? C.gold : C.border);
    M5.Display.setFont(&fonts::FreeSansBold9pt7b);
    M5.Display.setTextDatum(textdatum_t::middle_center);
    M5.Display.setTextColor(!s_picker_ppm ? C.bg : C.txt);
    M5.Display.drawString("BAND SWEEP", t1x + tw / 2, ty + th / 2);

    M5.Display.fillRoundRect(t2x, ty, tw, th, 10, s_picker_ppm ? C.emerald : C.panel);
    M5.Display.drawRoundRect(t2x, ty, tw, th, 10, s_picker_ppm ? C.gold : C.border);
    M5.Display.setTextColor(s_picker_ppm ? C.bg : C.txt);
    M5.Display.drawString("PPM CFO LOCK", t2x + tw / 2, ty + th / 2);

    // Close button
    int clx = PK_X + PK_W - 110;
    M5.Display.fillRoundRect(clx, ty, 92, th, 10, C.red);
    M5.Display.setTextColor(C.txt);
    M5.Display.drawString("CLOSE", clx + 46, ty + th / 2);

    // 4 x 3 Grid of 12 Visual Band Tiles!
    const int cols = 4;
    const int gx0 = PK_X + 20, gy0 = PK_Y + 72;
    const int bw = 224, bh = 104, gapx = 14, gapy = 14;
    for (int i = 0; i < NUM_RADAR_BANDS; i++) {
        int r = i / cols, c = i % cols;
        int x = gx0 + c * (bw + gapx);
        int y = gy0 + r * (bh + gapy);
        const RadarBandDef &b = kRadarBands[i];
        bool cur = (i == s_picker_cur);
        bool active = (i == s_snap.band_idx && (s_snap.mode == RADAR_BAND || s_snap.mode == RADAR_PPM));
        uint16_t sc = service_color(b.svc);

        M5.Display.fillRoundRect(x, y, bw, bh, 12, active ? rgb(18, 48, 66) : C.panel);
        M5.Display.drawRoundRect(x, y, bw, bh, 12, cur ? C.gold : (active ? C.emerald : C.border));
        if (cur) M5.Display.drawRoundRect(x + 1, y + 1, bw - 2, bh - 2, 11, C.gold);
        // Colored service accent bar on left edge
        M5.Display.fillRoundRect(x + 6, y + 10, 7, bh - 20, 3, sc);

        M5.Display.setFont(&fonts::FreeSansBold12pt7b);
        M5.Display.setTextDatum(textdatum_t::middle_left);
        M5.Display.setTextColor(C.txt);
        M5.Display.drawString(b.name, x + 22, y + 34);

        M5.Display.setFont(&fonts::FreeSans9pt7b);
        M5.Display.setTextColor(sc);
        M5.Display.drawString(b.range_str, x + 22, y + 64);

        char pm[24];
        snprintf(pm, sizeof(pm), "PPM %.2fM", b.ppm_center_hz / 1e6);
        M5.Display.setFont(&fonts::Font0);
        M5.Display.setTextColor(C.dim);
        M5.Display.drawString(pm, x + 22, y + 88);
    }

    // Bottom Strip: Quick All-Band Buttons + Keyboard Custom MHz Entry
    int by = PK_Y + PK_H - 64;
    M5.Display.fillRoundRect(PK_X + 20, by, 170, 48, 10, s_snap.mode == RADAR_SMART ? C.emerald : C.blue);
    M5.Display.setFont(&fonts::FreeSansBold9pt7b);
    M5.Display.setTextDatum(textdatum_t::middle_center);
    M5.Display.setTextColor(s_snap.mode == RADAR_SMART ? C.bg : C.txt);
    M5.Display.drawString("SMART ALL", PK_X + 105, by + 24);

    M5.Display.fillRoundRect(PK_X + 204, by, 190, 48, 10, s_snap.mode == RADAR_FULL ? C.emerald : C.blue);
    M5.Display.setTextColor(s_snap.mode == RADAR_FULL ? C.bg : C.txt);
    M5.Display.drawString("FULL 24-1766M", PK_X + 299, by + 24);

    // Custom MHz input box (type digits on keyboard + Enter -> locks PPM to that exact MHz!)
    int inx = PK_X + 412, inw = 394;
    M5.Display.fillRoundRect(inx, by, inw, 48, 10, C.bg);
    M5.Display.drawRoundRect(inx, by, inw, 48, 10, s_custom_mhz[0] ? C.gold : C.border);
    M5.Display.setTextDatum(textdatum_t::middle_left);
    M5.Display.setFont(&fonts::FreeSansBold12pt7b);
    if (s_custom_mhz[0]) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%s MHz", s_custom_mhz);
        M5.Display.setTextColor(C.gold);
        M5.Display.drawString(buf, inx + 14, by + 24);
    } else {
        M5.Display.setFont(&fonts::FreeSans9pt7b);
        M5.Display.setTextColor(C.dim);
        M5.Display.drawString("Type custom MHz on keyboard + Enter...", inx + 14, by + 24);
    }

    int gox = PK_X + 818;
    M5.Display.fillRoundRect(gox, by, 142, 48, 10, s_custom_mhz[0] ? C.emerald : C.panel);
    M5.Display.drawRoundRect(gox, by, 142, 48, 10, s_custom_mhz[0] ? C.gold : C.border);
    M5.Display.setFont(&fonts::FreeSansBold9pt7b);
    M5.Display.setTextDatum(textdatum_t::middle_center);
    M5.Display.setTextColor(s_custom_mhz[0] ? C.bg : C.dim);
    M5.Display.drawString("TUNE PPM", gox + 71, by + 24);

    s_picker_dirty = false;
}

void close_picker() {
    s_picker_open = false;
    s_custom_mhz[0] = '\0';
    s_ctrl_dirty = true;
    draw_header();
    draw_polar_scope();
    draw_forensic_panel();
    draw_controls();
}

void apply_custom_mhz() {
    double mhz = atof(s_custom_mhz);
    if (mhz >= 0.5 && mhz <= 1765.0) {
        radar_set_custom_ppm_freq((uint32_t)(mhz * 1e6 + 0.5));
        close_picker();
    }
}

void handle_picker_tap(int tx, int ty) {
    if (tx < PK_X || tx > PK_X + PK_W || ty < PK_Y || ty > PK_Y + PK_H) {
        close_picker();
        return;
    }
    // Top toggle row
    if (ty < PK_Y + 64) {
        if (tx >= PK_X + 350 && tx <= PK_X + 530) { s_picker_ppm = false; s_picker_dirty = true; }
        else if (tx >= PK_X + 540 && tx <= PK_X + 720) { s_picker_ppm = true; s_picker_dirty = true; }
        else if (tx >= PK_X + PK_W - 115) { close_picker(); }
        return;
    }
    // Bottom quick strip
    int by = PK_Y + PK_H - 64;
    if (ty >= by - 4) {
        if (tx >= PK_X + 20 && tx <= PK_X + 190) { radar_set_mode(RADAR_SMART); close_picker(); }
        else if (tx >= PK_X + 204 && tx <= PK_X + 394) { radar_set_mode(RADAR_FULL); close_picker(); }
        else if (tx >= PK_X + 818 && s_custom_mhz[0]) { apply_custom_mhz(); }
        return;
    }
    // 4 x 3 Band Grid
    const int gx0 = PK_X + 20, gy0 = PK_Y + 72, bw = 224, bh = 104, gapx = 14, gapy = 14;
    int col = (tx - gx0) / (bw + gapx);
    int row = (ty - gy0) / (bh + gapy);
    if (col >= 0 && col < 4 && row >= 0 && row < 3) {
        int idx = row * 4 + col;
        s_picker_cur = idx;
        radar_select_band(idx, s_picker_ppm);
        close_picker();
    }
}

void go_to_launcher() {
    const esp_partition_t *factory =
        esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, nullptr);
    esp_app_desc_t desc;
    if (!factory || esp_ota_get_partition_description(factory, &desc) != ESP_OK) return;
    radar_set_paused(true);
    radar_usb_power_off();
    if (esp_ota_set_boot_partition(factory) != ESP_OK) return;
    M5.Display.setBrightness(0);
    vTaskDelay(pdMS_TO_TICKS(60));
    esp_restart();
}

void do_power_off() {
    radar_set_paused(true);
    radar_usb_power_off();
    M5.Display.setBrightness(0);
    vTaskDelay(pdMS_TO_TICKS(80));
    M5.Power.powerOff();
    // If USB-C keeps it awake, restore brightness gracefully
    M5.Display.setBrightness(240);
}

constexpr int PW_W = 540, PW_H = 260;
constexpr int PW_X = (W - PW_W) / 2;
constexpr int PW_Y = BODY_Y + (BODY_H - PW_H) / 2;

void draw_power_modal() {
    M5.Display.fillRoundRect(PW_X, PW_Y, PW_W, PW_H, 16, rgb(14, 20, 38));
    M5.Display.drawRoundRect(PW_X, PW_Y, PW_W, PW_H, 16, C.amber);
    M5.Display.drawRoundRect(PW_X + 1, PW_Y + 1, PW_W - 2, PW_H - 2, 15, C.amber);

    M5.Display.setFont(&fonts::FreeSansBold12pt7b);
    M5.Display.setTextDatum(textdatum_t::middle_center);
    M5.Display.setTextColor(C.txt);
    M5.Display.drawString("POWER / EXIT", PW_X + PW_W / 2, PW_Y + 38);

    // 3 big clear action buttons
    int by = PW_Y + 84, bh = 74, bw = 236;
    M5.Display.fillRoundRect(PW_X + 24, by, bw, bh, 12, C.blue);
    M5.Display.drawRoundRect(PW_X + 24, by, bw, bh, 12, C.cyan);
    M5.Display.setTextColor(C.txt);
    M5.Display.drawString("M5 LAUNCHER", PW_X + 24 + bw / 2, by + bh / 2);

    M5.Display.fillRoundRect(PW_X + 280, by, bw, bh, 12, C.red);
    M5.Display.drawRoundRect(PW_X + 280, by, bw, bh, 12, C.amber);
    M5.Display.setTextColor(C.txt);
    M5.Display.drawString("POWER OFF", PW_X + 280 + bw / 2, by + bh / 2);

    // Cancel bar
    int cy = PW_Y + 180;
    M5.Display.fillRoundRect(PW_X + 120, cy, PW_W - 240, 54, 12, C.panel);
    M5.Display.drawRoundRect(PW_X + 120, cy, PW_W - 240, 54, 12, C.border);
    M5.Display.setTextColor(C.dim);
    M5.Display.drawString("CANCEL", PW_X + PW_W / 2, cy + 27);
    s_pwr_dirty = false;
}

void close_power_modal() {
    s_pwr_open = false;
    s_ctrl_dirty = true;
    draw_header();
    draw_polar_scope();
    draw_forensic_panel();
    draw_controls();
}

void handle_power_tap(int tx, int ty) {
    if (tx < PW_X || tx > PW_X + PW_W || ty < PW_Y || ty > PW_Y + PW_H) {
        close_power_modal();
        return;
    }
    int by = PW_Y + 84, bh = 74;
    if (ty >= by && ty <= by + bh) {
        if (tx >= PW_X + 24 && tx <= PW_X + 260) { go_to_launcher(); return; }
        if (tx >= PW_X + 280 && tx <= PW_X + 516) { do_power_off(); close_power_modal(); return; }
    }
    if (ty >= PW_Y + 174) close_power_modal();
}

void open_band_picker(bool start_in_ppm) {
    s_picker_open = true;
    s_picker_ppm = start_in_ppm;
    s_picker_cur = s_snap.band_idx;
    s_custom_mhz[0] = '\0';
    s_picker_dirty = true;
    s_ctrl_dirty = true;
}

void flip_rotation() {
    s_rot = (s_rot == 3) ? 1 : 3;
    M5.Display.setRotation(s_rot);
    M5.Display.fillScreen(C.bg);
    nvs_handle_t h;
    if (nvs_open("qradar", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "rot", s_rot);
        nvs_commit(h);
        nvs_close(h);
    }
    s_ctrl_dirty = true;
    draw_header();
    draw_polar_scope();
    draw_forensic_panel();
    draw_controls();
    if (s_picker_open) draw_band_picker();
}

void toggle_listen_selected() {
    if (s_snap.listening) {
        radar_set_listen(false, 0);
    } else {
        const Emitter *e = get_selected_emitter();
        if (e) radar_set_listen(true, (uint32_t)llround(e->freq_hz));
    }
    s_ctrl_dirty = true;
}

void handle_ctrl_btn(int col) {
    switch (col) {
        case 0: radar_set_mode(RADAR_SMART); break;
        case 1: radar_set_mode(RADAR_FULL); break;
        case 2: open_band_picker(s_snap.mode == RADAR_PPM); break;
        case 3:
            if (s_snap.mode == RADAR_BAND) radar_select_band(s_snap.band_idx, true);
            else radar_select_band(s_snap.band_idx, false);
            break;
        case 4: s_sort = (EmitterSort)((s_sort + 1) % SORT_COUNT); s_scroll = 0; break;
        case 5:
            s_gain_idx = (s_gain_idx + 1) % 5;
            if (kGainPresets[s_gain_idx] < 0) radar_set_gain_auto(true);
            else radar_set_gain_tenth_db(kGainPresets[s_gain_idx]);
            break;
        case 6: radar_set_paused(!s_snap.paused); break;
        case 7: radar_set_ping(!s_snap.ping_enabled); break;
        case 8: radar_clear_emitters(); s_sel_id = 0; s_scroll = 0; break;
    }
    s_ctrl_dirty = true;
}

void select_step(int dir) {
    if (s_sorted.empty()) return;
    int pos = 0;
    for (int i = 0; i < (int)s_sorted.size(); i++) {
        if (s_snap.emitters[s_sorted[i]].id == s_sel_id) { pos = i; break; }
    }
    pos = std::clamp(pos + dir, 0, (int)s_sorted.size() - 1);
    s_sel_id = s_snap.emitters[s_sorted[pos]].id;
    if (pos < s_scroll) s_scroll = pos;
    if (pos >= s_scroll + 9) s_scroll = pos - 8;
    if (s_snap.listening) {
        radar_set_listen(true, (uint32_t)llround(s_snap.emitters[s_sorted[pos]].freq_hz));
    }
}

void handle_touch() {
    auto td = M5.Touch.getDetail();
    bool touching = td.isPressed();
    bool pressed = touching && !s_was_touch;
    s_was_touch = touching;
    if (!pressed) return;

    int tx = td.x, ty = td.y;

    if (s_pwr_open) {
        handle_power_tap(tx, ty);
        return;
    }

    if (s_picker_open) {
        handle_picker_tap(tx, ty);
        return;
    }

    if (ty < HDR_H) {
        if (tx >= 344 && tx <= 684) open_band_picker(s_snap.mode == RADAR_PPM);
        else if (tx >= 948 && tx <= 1018) flip_rotation();
        else if (tx >= 1022 && tx <= 1098) { s_pwr_open = true; s_pwr_dirty = true; draw_header(); }
        else if (tx >= 1102) toggle_listen_selected();
        return;
    }

    if (ty >= CTRL_Y) {
        const int n = 9, pad = 10, gap = 8;
        const int bw = (W - 2 * pad - (n - 1) * gap) / n;
        int col = (tx - pad) / (bw + gap);
        if (col >= 0 && col < n) handle_ctrl_btn(col);
        return;
    }

    if (tx < SCOPE_W) {
        const int cx = SCOPE_W / 2, cy = BODY_H / 2, max_r = 244;
        int lx = tx, ly = ty - BODY_Y;
        int best_d2 = 42 * 42;
        uint32_t best_id = 0;
        for (int i = 0; i < s_snap.emitter_count; i++) {
            const Emitter &e = s_snap.emitters[i];
            float deg = 0, rf = 0.5f;
            emitter_to_polar(e, &deg, &rf);
            float rad = (deg - 90.0f) * (kPi / 180.0f);
            int px = cx + (int)(cosf(rad) * (rf * max_r));
            int py = cy + (int)(sinf(rad) * (rf * max_r));
            int d2 = (lx - px) * (lx - px) + (ly - py) * (ly - py);
            if (d2 < best_d2) { best_d2 = d2; best_id = e.id; }
        }
        if (best_id) {
            s_sel_id = best_id;
            if (s_snap.listening) {
                const Emitter *e = get_selected_emitter();
                if (e) radar_set_listen(true, (uint32_t)llround(e->freq_hz));
            }
        }
        return;
    }

    if (tx >= PANEL_X && ty >= BODY_Y + 42 && ty < BODY_Y + 344) {
        int row = (ty - (BODY_Y + 42)) / 32;
        int idx = s_scroll + row;
        if (idx >= 0 && idx < (int)s_sorted.size()) {
            s_sel_id = s_snap.emitters[s_sorted[idx]].id;
            if (s_snap.listening) {
                radar_set_listen(true, (uint32_t)llround(s_snap.emitters[s_sorted[idx]].freq_hz));
            }
        }
    }
}

void handle_keyboard() {
    kbd_poll();
    int key;
    while ((key = kbd_take()) != 0) {
        if (s_pwr_open) {
            if (key == K_ESC) close_power_modal();
            else if (key == 'l' || key == 'L') go_to_launcher();
            else if (key == 'o' || key == 'O') { do_power_off(); close_power_modal(); }
            continue;
        }

        if (s_picker_open) {
            size_t len = strlen(s_custom_mhz);
            if (key == K_ESC) {
                close_picker();
            } else if (key == K_TAB) {
                s_picker_ppm = !s_picker_ppm;
                s_picker_dirty = true;
            } else if (key == K_LEFT) {
                s_picker_cur = (s_picker_cur + NUM_RADAR_BANDS - 1) % NUM_RADAR_BANDS;
                s_picker_dirty = true;
            } else if (key == K_RIGHT) {
                s_picker_cur = (s_picker_cur + 1) % NUM_RADAR_BANDS;
                s_picker_dirty = true;
            } else if (key == K_UP) {
                s_picker_cur = (s_picker_cur + NUM_RADAR_BANDS - 4) % NUM_RADAR_BANDS;
                s_picker_dirty = true;
            } else if (key == K_DOWN) {
                s_picker_cur = (s_picker_cur + 4) % NUM_RADAR_BANDS;
                s_picker_dirty = true;
            } else if (key == K_BS || key == K_DEL) {
                if (len > 0) { s_custom_mhz[len - 1] = '\0'; s_picker_dirty = true; }
            } else if ((key >= '0' && key <= '9') || key == '.') {
                if (len < 10 && (key != '.' || strchr(s_custom_mhz, '.') == nullptr)) {
                    s_custom_mhz[len] = (char)key;
                    s_custom_mhz[len + 1] = '\0';
                    s_picker_dirty = true;
                }
            } else if (key == K_ENTER) {
                if (s_custom_mhz[0]) {
                    apply_custom_mhz();
                } else {
                    radar_select_band(s_picker_cur, s_picker_ppm);
                    close_picker();
                }
            }
            continue;
        }

        // Pressing a digit on main screen opens Band Picker straight into custom MHz entry!
        if (key >= '0' && key <= '9') {
            if (key == '1') { handle_ctrl_btn(0); continue; }
            if (key == '2') { handle_ctrl_btn(1); continue; }
            if (key == '3') { open_band_picker(true); continue; }
            open_band_picker(true);
            s_custom_mhz[0] = (char)key;
            s_custom_mhz[1] = '\0';
            s_picker_dirty = true;
            continue;
        }

        switch (key) {
            case 'b': case 'B': open_band_picker(false); break;
            case 'm': case 'M': handle_ctrl_btn(3); break;  // toggle BAND <-> PPM
            case 's': case 'S': handle_ctrl_btn(4); break;
            case 'g': case 'G': handle_ctrl_btn(5); break;
            case K_ESC:
            case 'z': case 'Z': radar_set_paused(!s_snap.paused); s_ctrl_dirty = true; break;
            case ' ': case K_ENTER: toggle_listen_selected(); break;
            case 'p': case 'P': handle_ctrl_btn(7); break;
            case 'c': case 'C': handle_ctrl_btn(8); break;
            case 'r': case 'R': flip_rotation(); break;
            case K_UP:   select_step(-1); break;
            case K_DOWN: select_step(+1); break;
            case '+': case '=':
                s_vol = (uint8_t)std::min(255, (int)s_vol + 35);
                radar_set_volume(s_vol);
                break;
            case '-': case '_':
                s_vol = (uint8_t)std::max(0, (int)s_vol - 35);
                radar_set_volume(s_vol);
                break;
            case 'x': case 'X':
                s_vol = (s_vol > 0) ? 0 : 170;
                radar_set_volume(s_vol);
                break;
            default: break;
        }
    }
}

} // namespace

void ui_init() {
    nvs_handle_t h;
    if (nvs_open("qradar", NVS_READONLY, &h) == ESP_OK) {
        uint8_t saved = 3;
        if (nvs_get_u8(h, "rot", &saved) == ESP_OK && (saved == 1 || saved == 3)) s_rot = saved;
        nvs_close(h);
    }
    M5.Display.setRotation(s_rot);
    M5.Display.setBrightness(240);

    C.bg      = rgb(5, 8, 18);
    C.hdr     = rgb(10, 16, 30);
    C.panel   = rgb(16, 24, 44);
    C.border  = rgb(34, 62, 98);
    C.dim     = rgb(102, 124, 158);
    C.txt     = rgb(236, 244, 255);
    C.cyan    = rgb(28, 224, 255);
    C.green   = rgb(52, 230, 128);
    C.emerald = rgb(24, 242, 158);
    C.amber   = rgb(255, 178, 32);
    C.red     = rgb(255, 64, 86);
    C.magenta = rgb(242, 78, 212);
    C.gold    = rgb(255, 226, 56);
    C.blue    = rgb(26, 94, 208);

    s_hdr.setPsram(true);   s_hdr.setColorDepth(16);   s_hdr.createSprite(W, HDR_H);
    s_scope.setPsram(true); s_scope.setColorDepth(16); s_scope.createSprite(SCOPE_W, BODY_H);
    s_panel.setPsram(true); s_panel.setColorDepth(16); s_panel.createSprite(PANEL_W, BODY_H);
    s_ctrl.setPsram(true);  s_ctrl.setColorDepth(16);  s_ctrl.createSprite(W, CTRL_H);

    M5.Display.fillScreen(C.bg);
    radar_get_snapshot(&s_snap);
    rebuild_sorted_list();
    draw_header();
    draw_polar_scope();
    draw_forensic_panel();
    draw_controls();
}

void ui_tick() {
    M5.update();
    radar_usb_power_poll();

    RadarMode prev_mode = s_snap.mode;
    bool prev_listen = s_snap.listening;
    bool prev_paused = s_snap.paused;
    bool prev_ping = s_snap.ping_enabled;
    int prev_band = s_snap.band_idx;
    radar_get_snapshot(&s_snap);
    rebuild_sorted_list();

    if (s_snap.mode != prev_mode || s_snap.listening != prev_listen ||
        s_snap.paused != prev_paused || s_snap.ping_enabled != prev_ping ||
        s_snap.band_idx != prev_band) {
        s_ctrl_dirty = true;
    }

    handle_touch();
    handle_keyboard();

    if (s_pwr_open) {
        if (s_pwr_dirty) draw_power_modal();
        return;
    }

    if (s_picker_open) {
        if (s_ctrl_dirty) { draw_controls(); s_ctrl_dirty = false; }
        if (s_picker_dirty) draw_band_picker();
        return;
    }

    uint32_t t = now_ms();
    if (t - s_last_draw_ms >= 65u) {
        s_last_draw_ms = t;
        draw_header();
        draw_polar_scope();
        draw_forensic_panel();
        if (s_ctrl_dirty) {
            draw_controls();
            s_ctrl_dirty = false;
        }
    }
}
