# Tab5 Wideband Quartz Radar

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

Full-range RF Emitter & Quartz Crystal Polar Radar for the **M5Stack Tab5** (`ESP32-P4`, 1280×720 IPS touch, ES8388 speaker, High-Speed USB-A Host) with an **RTL-SDR Blog V4** (`24 MHz – 1.766 GHz`, plus `1–28.8 MHz` via the Blog V4 built-in upconverter).

Works both standalone over USB-C and alongside **[M5Launcher](https://github.com/bmorcelli/Launcher)** OTA slots.

## Features

- **4 Radar Sweep Modes:**
  - **`SMART`** — Fast ~3-second multi-band sweep across FM, Airband, 2m Ham, NOAA, 315/433/915 ISM, FRS/GMRS, UHF, Cell 700/850, 1090 ADS-B, and L-Band.
  - **`FULL 1.7G`** — Continuous 1.75 MHz stepping sweep across the entire `24 MHz – 1,766 MHz` RTL-SDR Blog V4 range.
  - **`BAND SWEEP`** — Pick any of 12 bands from the visual **4×3 Band Picker (`BANDS...`)** and zoom the entire 360° radar compass ring to that exact band.
  - **`PPM CFO LOCK`** — Lock onto any preset band or custom MHz (`0.5–1765 MHz`) at 25 Hz and plot every emitter around the 360° dial by its **quartz crystal offset (`-40..+40 ppm`)**.
- **Parabolic 2048-pt FFT Crystal Fingerprinting (`2.048 MSPS`):**
  - Exact `1.000 kHz/bin` FFT with 3-point logarithmic parabolic interpolation (~100 Hz carrier precision).
  - Computes crystal offset (`CFO ppm`), crystal jitter, max self-referenced drift (`Δppm`), `-10 dB` occupied bandwidth, and auto-labels services (`FM`, `AIR`, `NOAA`, `HAM`, `ISM`, `FRS`, `UHF`, `CELL`, `ADSB`, `LBND`, `HF`).
  - Highlights **`NEW`** emitters (pulsing gold halo), drifting crystals (**`DRF!`** red alert halo), and burst transmitters (**`BST`**).
- **Forensic Target Inspector & Instant `LISTEN` Audio:**
  - Tap any blip on the polar scope or row in the sortable target table (`PWR` / `NEW` / `DRF` / `FRQ`) to inspect its **32-pass Crystal Drift Sparkline (`±10 ppm`)** and **Live Mini-Spectrum**.
  - Tap **`LISTEN`** (or press `Space` / `Enter`) for instant `32 kHz` demodulated audio directly on the continuous `2.048 MSPS` stream (zero USB stop/restart!).
- **Clean Controls & Tab5 Keyboard (`0x6D`):**
  - **`STOP` / `START`** (`Esc` / `z`) freezes/resumes the sweep & audio cleanly.
  - **`ROT`** (`r`) flips 180° (persisted in NVS).
  - **`OFF`** opens the **Power / Exit** dialog (**M5 Launcher** / **Power Off**, cutting USB-A 5V power first).
  - Keyboard: `1` SMART · `2` FULL · `3` PPM · `b` Band Picker (arrows + Enter, or type custom MHz) · `↑/↓` select target · `Space/Enter` Listen · `s` sort · `g` gain · `p` sonar ping · `c` clear · `+/-/x` volume/mute.

## Build

Requires **ESP-IDF v5.5+** (`esp32p4`) and [`hardcoreerik/esp-rtl-sdr`](https://github.com/hardcoreerik/esp-rtl-sdr) placed in `components/esp_rtl_sdr` (AGPL-3.0-only, kept outside this repository):

```bash
git clone https://github.com/hardcoreerik/esp-rtl-sdr.git components/esp_rtl_sdr
idf.py set-target esp32p4
idf.py build
```

Flash standalone (`idf.py -p /dev/ttyACM0 flash`), or copy `build/tab5_quartz_radar.bin` onto your microSD card to install via **M5Launcher**.

## License

[MITNC-1.0](LICENSE) (`LicenseRef-MITNC-1.0`) for this repository's source files (`main/`) — permissive MIT-style terms for everyone except Anthropic, PBC. See [LICENSE](LICENSE).

The external `esp_rtl_sdr` USB Host driver component is licensed under `AGPL-3.0-only` by its upstream author and is not included in this repository. Because `MITNC-1.0` is not AGPL-compatible, builds linked with `esp_rtl_sdr` are for local/personal use only and cannot be redistributed as combined binaries under `MITNC-1.0`. Earlier releases published under MIT remain subject to MIT as distributed.
