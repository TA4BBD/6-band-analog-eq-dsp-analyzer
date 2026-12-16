# 6-Band Active Analog Audio Equalizer & Real-Time DSP Analyzer

![Hardware](https://img.shields.io/badge/Hardware-LM324%20%7C%20Perfboard-blue?style=flat-square)
![MCU](https://img.shields.io/badge/MCU-ESP32--S3%20(FreeRTOS)-red?style=flat-square)
![Software](https://img.shields.io/badge/DSP%20%26%20GUI-MATLAB%20(Zero--Toolbox)-orange?style=flat-square)
![Sampling](https://img.shields.io/badge/ADC-2%20Ch%20%40%2010%20kHz%20%7C%20921600%20baud-brightgreen?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-lightgrey?style=flat-square)

An end-to-end **mixed-signal hardware and DSP project** combining a hand-soldered 6-band active analog audio equalizer (159 Hz – 7.23 kHz), a dual-core FreeRTOS telemetry pipeline on an **ESP32-S3**, and a zero-toolbox **MATLAB real-time analyzer** with a parallel 6-band IIR digital equalizer for live **Hardware-in-the-Loop (HIL)** spectral comparison.

> **[Demo GIF Placeholder]**
> ![Live Equalizer & FFT Demo](media/demo.gif)
> *Real-time response while sweeping physical potentiometers (P1–P6): Raw input (Blue), Analog EQ hardware output (Red), and parallel IIR Digital EQ model (Green).*

---

## Key Highlights

- **Single-Supply Analog Front-End:** Operated from a single $+5\text{ V}$ RC-filtered rail using a buffered $1.57\text{ V}$ virtual ground ($V_{ref}$) aligned to the center of the ESP32-S3 ADC range.
- **Phase-Coherent 6-Band Filter Bank:** All 6 parallel bands (1st-order LPF, 4× 2nd-order MFB BPFs, 1st-order HPF) use inverting topologies to prevent phase cancellation at the summing node.
- **Zero-Drop Dual-Core Telemetry:** Solved UART-blocking sample drops using ESP32-S3 FreeRTOS multi-core separation (Core 1 ADC sampling, Core 0 `921600 baud` binary UART framing) with ping-pong double buffering.
- **Analog vs. Digital HIL Validation:** Streams raw pre-amp (`GPIO 1`) and equalized (`GPIO 2`) signals simultaneously into MATLAB, computing live Hann-windowed FFT, 6-band RMS levels, and real-time spectral correlation against a software IIR twin.
- **ADC Input Protection:** Dedicated `1 kΩ + 22 nF` RC anti-aliasing filters and `1N4148` clamping diodes safeguard microcontroller pins against rail overshoots.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Input["Audio Input & Pre-Amp (U1)"]
        A[Electret Mic / 3.5mm AUX] --> B[SPDT Switch]
        B --> C["Pre-Amp U1B (10x Inverting)"]
        V["5V RC Filter + Vref Buffer (1.57V)"] -.-> C
    end

    subgraph EQ["6-Band Parallel Active Filter Bank (U2 & U3)"]
        C --> F1["B1: 159 Hz LPF (U2A)"]
        C --> F2["B2: 323 Hz MFB BPF (U2B)"]
        C --> F3["B3: 690 Hz MFB BPF (U2C)"]
        C --> F4["B4: 1517 Hz MFB BPF (U2D)"]
        C --> F5["B5: 3283 Hz MFB BPF (U3A)"]
        C --> F6["B6: 7234 Hz HPF (U3B)"]
        F1 & F2 & F3 & F4 & F5 & F6 --> P["P1–P6 Pots (10 kΩ -> Vref)"]
        P --> SUM["Inverting Summer (U3C)"]
    end

    subgraph MCU["ESP32-S3 Dual-Core Acquisition"]
        C --> PROT1["RC Filter + 1N4148 Clamp"] --> G1["GPIO 1 (Raw)"]
        SUM --> PROT2["RC Filter + 1N4148 Clamp"] --> G2["GPIO 2 (EQ)"]
        G1 & G2 --> CORE1["Core 1: 10 kHz/ch 12-bit ADC"]
        CORE1 -->|Double Buffer| CORE0["Core 0: 921600 baud UART (0xFFFF)"]
    end

    subgraph PC["MATLAB Real-Time DSP & HIL Suite"]
        CORE0 --> FFT["Live Oscilloscope, Hann FFT & 6-Band RMS"]
        CORE0 --> DIG["6-Band Digital IIR Twin (Q = 1.05 / 2.2 / 4.0)"]
        DIG --> CMP["Analog vs. Digital Spectral Correlation & Audio Playback"]
    end
```

---

## Hardware Design — 6-Band Filter Specifications

Built on perforated PCB using three **LM324** quad op-amps and housed in a custom 3D-printed angled console enclosure.

| Band | Op-Amp | Topology | Center / Cutoff ($f_0 / f_c$) | -3 dB Bandwidth | $Q$ Factor | Midband Gain | Key Components |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **P1 — Sub-Bass** | `U2A` | 1st-Order LPF | **159.2 Hz** | 0 – 159 Hz | — | 1.00× | `10 kΩ`, `10 kΩ`, `100 nF` |
| **P2 — Bass** | `U2B` | 2nd-Order MFB BPF | **322.9 Hz** | 204 – 512 Hz | 1.05 | 1.10× | `10 kΩ`, `10 kΩ`, `22 kΩ`, `47 nF` |
| **P3 — Low-Mid** | `U2C` | 2nd-Order MFB BPF | **689.8 Hz** | 435 – 1093 Hz | 1.05 | 1.10× | `10 kΩ`, `10 kΩ`, `22 kΩ`, `22 nF` |
| **P4 — High-Mid** | `U2D` | 2nd-Order MFB BPF | **1517.5 Hz** | 958 – 2405 Hz | 1.05 | 1.10× | `10 kΩ`, `10 kΩ`, `22 kΩ`, `10 nF` |
| **P5 — Presence** | `U3A` | 2nd-Order MFB BPF | **3283.1 Hz** | 2057 – 5240 Hz | 1.03 | 1.06× | `4.7 kΩ`, `4.7 kΩ`, `10 kΩ`, `10 nF` |
| **P6 — Treble** | `U3B` | 1st-Order HPF | **7234.3 Hz** | > 7.23 kHz* | — | 1.00× | `2.2 kΩ`, `2.2 kΩ`, `10 nF` |

*\*Note on Band 6 & Nyquist Limit: With a `10 kHz`/channel ADC sampling rate ($f_{Nyquist} = 5\text{ kHz}$), Bands 1–5 operate fully inside the digitized spectrum, while Band 6 appears as a high-frequency roll-in above `4.2 kHz`—serving as a practical demonstration of Nyquist–Shannon sampling limits.*

### Circuit Schematic

[![Interactive KiCad-Style Schematic](hardware/schematic_preview.png)](https://<kullanici-adin>.github.io/6-band-analog-eq-dsp-analyzer/hardware/schematic.html)

> **[Open Live Interactive Schematic](https://<kullanici-adin>.github.io/6-band-analog-eq-dsp-analyzer/hardware/schematic.html)** — Click components or `M2–M5` nodes to inspect multimeter verification values, highlight `Vref` / `PRE_AMP_OUT` / `SUM_NODE` nets, or export SVG/PNG.
| Hardware Assembly | Perfboard Soldering |
| :---: | :---: |
| ![Hardware Enclosure](media/hardware_build.png) | ![Perfboard Bottom](media/pcb_soldering.png) |

---

## Firmware Architecture (ESP32-S3 FreeRTOS)

The firmware in [`firmware/esp32s3_dual_adc/`](firmware/esp32s3_dual_adc/) streams synchronized dual-channel 12-bit ADC frames over USB-UART at `921600 baud`:

- **Core 1 (Acquisition Task):** Samples `GPIO 1` (Raw) and `GPIO 2` (EQ) at $100\text{ }\mu\text{s}$ intervals (`10 kHz`/ch) into an active `512`-sample interleaved buffer.
- **Core 0 (Telemetry Task):** Triggered via FreeRTOS semaphore once a buffer fills, transmits the frozen buffer while Core 1 immediately writes to the alternate buffer (**Double Buffering**).
- **Binary Packet Framing (`2050 bytes/packet`):**
  ```text
  [ 0xFFFF (2-byte Sync Header) ] [ Raw_0, EQ_0, Raw_1, EQ_1, ... Raw_511, EQ_511 (512 × 2 × uint16) ]
  ```

---

## MATLAB Real-Time DSP & HIL Analyzer

[`matlab/eq_analizor_v3.m`](matlab/eq_analizor_v3.m) runs with **zero external toolboxes** (custom Hann window, bilinear IIR filter bank, and vectorized resampling) and provides:

- **Live Telemetry:** Real-time Time-Domain Oscilloscope (DC `0–3.3 V` / AC zero-centered), calibrated Hann-windowed FFT, and 6-band RMS level meter.
- **Measured `Fs` Calibration:** Continuously measures actual incoming packet sample rate and allows one-click frequency-axis calibration.
- **Analog vs. Digital EQ Mode:** Runs a parallel 6-band IIR digital equalizer (`Q = 1.05` hardware-matched, `Q = 2.2`, or `Q = 4.0`) on the incoming `GPIO 1` signal, displaying live **Spectral Correlation (%)** and **RMSE** against the physical analog circuit (`GPIO 2`).
- **Start/Stop Recorder & Inspector:** Unlimited-duration recording with zoomable regional FFT analysis, A/B/C audio playback (Raw / Analog EQ / Digital EQ), and `.mat` export.

![MATLAB HIL Comparison](media/hil_comparison.png)

---

## Engineering Challenges & Debugging Notes

Real-world hardware integration surfaced several mixed-signal and embedded issues that were isolated and resolved systematically:

1. **UART Blocking Sample Loss:** Initial single-core polling stalled ADC sampling during `Serial.write()`, causing periodic `~22 ms` dropouts every `51 ms` (audible as robotic modulation). Resolved via FreeRTOS dual-core task pinning and ping-pong double buffering.
2. **Ground Continuity & Rail Shift on `U3`:** A cold solder joint on `U3 Pin 11` (`GND`) caused the summing amplifier output (`U3 Pin 8`) to float to `3.24 V` with only `1.34 V` across the IC supply pins. Isolated via referenced-GND multimeter diagnostics and resolved with a direct ground bus bridge.
3. **Band Overlap vs. Flat Passband Trade-off ($Q \approx 1.05$):** Parallel bands with $Q \approx 1.05$ preserve a smooth summed frequency response for music without comb-filtering notches, at the cost of adjacent-band bleed (`~-6.4 dB`) when muting a single potentiometer—verified directly against the software IIR twin at $Q = 1.05$ vs. $Q = 4.0$.
4. **Input Headroom Management:** Because `U1B` provides $10\times$ gain for electret microphone levels, line-level AUX testing requires attenuated input volume to keep `GPIO 1` below the `3.22 V` upper clipping threshold and prevent odd-order harmonics from bleeding into higher bands.

---

## Getting Started

1. **Flash Firmware:** Open `firmware/esp32s3_dual_adc/esp32s3_dual_adc.ino` in Arduino IDE, select **ESP32S3 Dev Module**, and upload. Close Serial Monitor before launching MATLAB.
2. **Run MATLAB Suite:**
   ```matlab
   % Replace COM11 with your ESP32-S3 port
   eq_analizor_v3('COM11')
   ```
3. **Calibrate & Validate:** Click **Baglan & Baslat**, wait 2–3 seconds, then click **Olculen Fs Uygula** to lock the FFT frequency axis to the exact measured ADC rate.

---

## Author

**Yusuf Sefa Durmaz**
- Portfolio / GitHub: `https://github.com/TA4BBD`
- LinkedIn: `https://linkedin.com/in/ysdurmaz`
