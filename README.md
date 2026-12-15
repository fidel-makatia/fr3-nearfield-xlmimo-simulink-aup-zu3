# 6G Upper-Midband FR3 (`15.0 GHz`) Radiating Near-Field XL-MIMO: Full-Wave Ansys HFSS Coupling, Sionna RT Same-Azimuth 3D Beamfocusing, Full Simulink HDL Coder & Live AUP-ZU3 FPGA Accelerator

![6G 15 GHz Radiating Near-Field XL-MIMO 3D Beamfocusing on Live AUP-ZU3](docs/nearfield_aup_zu3_preview.gif)

## Executive Overview

At **6G upper-midband FR3 (`15.0 GHz`, $\lambda_0 = 2.00\text{ cm}$)**, chaining `64` modular **4-patch Ansys HFSS sub-array tiles** (`48.0 mm` tile pitch = `256` total horizontal patch elements across a **`3.024 m`** architectural facade ribbon) pushes the **Rayleigh (Fraunhofer) radiating near-field boundary** out to:

$$d_{\text{Rayleigh}} = \frac{2 D^2}{\lambda_0} = \mathbf{915.09\text{ m}}$$

with a Fresnel 3 dB focal beamdepth scale $d_{\text{BD}} \approx D^2/(12.5\lambda_0) \approx 36.6\text{ m}$. Across urban street plazas ($r \in [6\text{ m}, 45\text{ m}] \ll d_{\text{Rayleigh}}$), electromagnetic wavefronts exhibit **`4.88` full wavelengths (`30.7 rad`) of spherical Fresnel phase curvature**. Conventional **5G far-field planar DFT beamsteering** forms an infinite-depth angular cone—causing catastrophic inter-user interference (`~0 dB` SINR) whenever two users (`UE1` near pedestrian AR terminal at `8.0–12.5 m` and `UE2` autonomous shuttle at `28.0–39.0 m`) lie along the **exact same azimuth angle ($\theta_1 \approx \theta_2$)**. By synthesizing exact **polar-domain $(\theta, r)$ spherical wavefront curvature** compensated for **full-wave Ansys HFSS mutual coupling**, the `64`-tile (`256`-element) XL-MIMO ribbon Pinch-Focuses RF energy into **finite-depth 3D focal spots in space**, multiplexing collinear users purely in range!

This repository delivers a complete **Electromagnetics-to-Silicon-in-the-Loop** system combining **Ansys HFSS 2025 R2**, **NVIDIA Sionna RT 2.2.1**, **MATLAB R2025a & Simulink (`.slx`) + Simulink HDL Coder**, **AMD Vivado 2026.1**, **live silicon execution on a Real Digital AUP-ZU3 (`XCZU3EG-2SFVC784E`) over USB-JTAG & `COM7` UART**, and a **photorealistic Blender 5.2 Cycles OptiX** `1920×1080` urban twin film.

---

## End-to-End Architecture & Measured Scorecard

| Pipeline Stage | Physical / Hardware Domain | Tool / Hardware Platform | Key Measured Result |
| :--- | :--- | :--- | :--- |
| **Stage 1** | Full-Wave `15.0 GHz` 4-Port Sub-Array Coupling & Scan | **Ansys HFSS 2025 R2** (`30-mil RO4350B`, `35 µm` Cu) | Interior match **`|S₂₂| = -7.61 dB`**, nearest coupling **`|S₂₁| = -23.31 dB`**, active broadside **`-8.51 dB`** |
| **Stage 2** | Same-Azimuth Multi-User 3D Spherical Beamfocusing | **NVIDIA Sionna RT 2.2.1** (Downtown Austin Twin) | Same-angle UE1 SINR **`-0.01 → +14.40 dB`** (`+14.41 dB`); Sum SE **`1.99 → 9.90 bps/Hz` (`4.97×`)** |
| **Stage 3** | Full Simulink Polar-Domain Precoder & Verilog RTL | **MATLAB R2025a + Simulink + HDL Coder** | `xlmimo_nearfield_beamfocusing.slx` → `NearField_Focus_DUT.v`; **`0 / 5,120`** bit errors (`100.00%` exact); 64-QAM EVM **`99.3% → 18.53%`** |
| **Stage 4** | Post-Route Implementation & Live Silicon HIL (`COM7`) | **AMD Vivado 2026.1 + Real Digital AUP-ZU3 (`XCZU3EG`)** | **`177.776 MHz`** PL clock (**`Fmax = 224.11 MHz`**, `WNS = +1.163 ns`); **`69` clks = `0.388 µs`/beamfocus** (**`2,576,656` focuses/s**); **`0 / 5,120`** silicon bit errors |
| **Stage 5–6** | IEEE Verification Suite & 3D Ray-Traced Visual Twin | **Matplotlib (300 DPI) + Blender 5.2 Cycles OptiX** | 4 multi-panel IEEE figures + `1920×1080 @ 24 fps` 3D volumetric focal-spot film |

---

## Stage 1 — Ansys HFSS 2025 R2: `15.0 GHz` XL-MIMO Sub-Array Mutual Coupling & Active Scan

![Ansys HFSS 15 GHz 4-Port XL-MIMO Sub-Array](05_figures/fig1_hfss_15ghz_xlmimo_subarray.png)

## Stage 2 — NVIDIA Sionna RT 2.2.1: Finite-Depth 3D Focal Spots & Same-Angle Range Multiplexing

![Sionna RT 3D Focal Spot Same-Angle User Separation](05_figures/fig2_sionna_3d_focal_spot_isolation.png)

## Stage 3 — Full MATLAB R2025a & Simulink (`.slx`) Model + Simulink HDL Coder RTL

![Simulink HDL Coder Polar-Domain Spherical Precoder](05_figures/fig3_simulink_hdl_polar_precoder.png)

## Stage 4 — AMD Vivado 2026.1 & Live Physical Real Digital AUP-ZU3 Execution (`COM7`)

![Live AUP-ZU3 Silicon Near-Field Beamfocusing Verification](05_figures/fig4_aup_zu3_silicon_nearfield_hil.png)

---

## Repository Structure

```text
fr3-nearfield-xlmimo-simulink-aup-zu3/
├── 01_hfss_nearfield/             # Ansys HFSS 2025 R2 15.0 GHz 4-port RO4350B sub-array FEM
│   ├── run_hfss_nearfield.py
│   └── export/                    # Touchstone .s4p, S-parameter & active scan CSVs, JSON
├── 02_sionna_nearfield/           # NVIDIA Sionna RT 2.2.1 + 64x64 HFSS-coupled spherical twin
│   ├── run_sionna_nearfield.py
│   ├── scene/                     # Standalone Downtown Austin 3D Mitsuba/GeoJSON twin
│   └── export/                    # 40-snapshot SINR/SE results, 80-beam stimulus & ROM CSVs
├── 03_simulink_rtl/               # MATLAB R2025a + Full Simulink (.slx) + Simulink HDL Coder
│   ├── build_simulink_nearfield.m
│   ├── xlmimo_nearfield_beamfocusing.slx
│   ├── hdlsrc/xlmimo_nearfield_beamfocusing/NearField_Focus_DUT.v
│   └── export/                    # Simulink block diagrams, 64-QAM constellations, JSON
├── 04_fpga_hil/                   # AMD Vivado 2026.1 & Live Physical AUP-ZU3 (XCZU3EG, COM7) HIL
│   ├── rtl/nearfield_axi_hil_top.v
│   ├── tb/tb_nearfield_controller.sv
│   ├── constraints/aup_zu3_nearfield.xdc
│   ├── build_zu3_nearfield.tcl
│   ├── run_hil_aup_zu3.py
│   └── export/                    # Post-route timing/power/util reports, live COM7 UART log, CSVs
├── 05_figures/                    # 4 IEEE 300-DPI publication figures
├── 06_video/                      # Low-RAM RTX 4070 Cycles OptiX 1080p 3D focal-spot film scripts
├── docs/nearfield_aup_zu3_preview.gif
└── tests/verify_project4_integrity.py
```
