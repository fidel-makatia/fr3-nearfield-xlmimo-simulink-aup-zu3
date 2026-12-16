# 6G FR3 (`15.0 GHz`) Near-Field XL-MIMO Digital Beamfocusing Accelerator on Live Zynq UltraScale+ (`AUP-ZU3`) with 8-Port Ansys HFSS & 256-Radiator Sionna RT Evaluation

![6G 15 GHz Radiating Near-Field XL-MIMO Digital Accelerator & 256-Radiator Ray-Traced Twin](docs/nearfield_aup_zu3_preview.gif)

## Scope & Scientific Attribution

This repository presents a two-part **6G upper-midband FR3 (`15.0 GHz`, $\lambda_0 = 2.00\text{ cm}$)** engineering study with a strict boundary between **hardware-verified digital FPGA execution** and **simulated electromagnetic/ray-traced wireless channel modeling**:

1. **Hardware-Verified Digital Beam-Weight Accelerator (Live Physical Real Digital AUP-ZU3, `XCZU3EG-2SFVC784E`, USB-JTAG + `COM7`):**
   - Synthesizes a 3-stage pipelined fixed-point polar-domain $(\theta, r)$ **2nd-order Fresnel spherical-wave + mutual-coupling phase pre-compensation accelerator** (`NearField_Focus_DUT`, generated from programmatic Simulink `xlmimo_nearfield_beamfocusing.slx` via **Simulink HDL Coder**) onto physical Zynq UltraScale+ silicon (`CSU_IDCODE = 0x14710093`).
   - Meets post-route timing at a **validated `177.776 MHz` PL clock** (`WNS = +1.305 ns`, `WHS = +0.022 ns`; timing-slack-estimated upper frequency `231.48 MHz`) using `619` system CLB LUTs (`178` HIL core LUTs), `4` `DSP48E2` slices, and `1` BRAM tile (`1.475 W` Vivado vectorless post-route power estimate).
   - Verifies **`0 / 69,120` bit mismatches** (`100.00%` exact) across **`5,120` urban-trajectory weights** (read back over JTAG from OCM) plus **`64,000` live on-silicon LFSR stress-test weights** (`CRC-32 = 0xFEEC720F`).
   - Separately characterizes **internal PL core 64-tile weight generation (`69` PL clocks = `0.3881 µs` → `2,576,656` weight-vectors/s internal compute rate)** vs. **measured end-to-end Cortex-A53 AXI4-Lite parameter write + PL compute + 64-word readout (`21.80 µs` via ARMv8 `CNTPCT_EL0` → `45,864` complete PS↔PL updates/s)**.
   - *Hardware boundary:* The FPGA generates and stores digital Q1.14 I/Q beamformer coefficients in AXI-accessible RAM; **no physical 15 GHz RF upconverter, 256-antenna OTA array, or wireless receiver is attached**.

2. **Simulated `256`-Radiator (`64`-Tile) Electromagnetic & 3D Ray-Traced Near-Field Study (**Ansys HFSS 2025 R2** + **NVIDIA Sionna RT 2.2.1** + **MATLAB R2025a**):**
   - **Unified Array Hierarchy:** `256` physical `15.0 GHz` microstrip patch radiators spaced at $d_{\text{elem}} = 12.00\text{ mm}$ ($0.600\,\lambda_0$, outer radiator span **`3.060 m`**) grouped via lossless $1:4$ corporate dividers ($\mathbf{F}_{256\times 64} = \mathbf{I}_{64} \otimes \tfrac{1}{2}\mathbf{1}_4$) into **`64` digital control tiles** spaced at $d_{\text{tile}} = 48.00\text{ mm}$ ($2.402\,\lambda_0$, tile-center span **`3.024 m`**, Rayleigh near-field boundary $d_{\text{Rayleigh}} = 2 D_{\text{tile}}^2 / \lambda_0 = \mathbf{915.09\text{ m}}$).
   - **Electromagnetic Model & Limitations:** Solves a full-wave **8-port (`2`-tile, `96 mm`)** subarray pair on `30-mil` Rogers RO4350B in Ansys HFSS 2025 R2 (committing ASCII Touchstone `.s8p` and corporate-reduced 2-tile `.s2p` directly to Git for clean-clone reproducibility without an HFSS license). Extrapolates lags `0..7` (`0..84 mm`) into a strictly passive banded symmetric Toeplitz radiator matrix $\mathbf{S}_{256\times 256}$ ($\sigma_{\max}(\mathbf{S}_{256}) = 0.2390 < 1$) and applies the multiport terminal feed-current operator $\mathbf{T}_{256\times 64} = (1 - S_{00})^{-1}(\mathbf{I}_{256} - \mathbf{S}_{256})\mathbf{F}_{256\times 64}$. *(Note: $\mathbf{S}_{256}$ is a translational 8-port subarray extrapolation rather than a 256-port monolithic FEM solve.)*
   - **Element-by-Element 3D Ray Tracing:** Instantiates **all `256` physical radiator coordinates** directly inside **NVIDIA Sionna RT 2.2.1** (`synthetic_array=False`) across Downtown Austin (`austin_canyon.xml`), evaluating three propagation regimes (**Collinear Same-Azimuth**, **Crossing/Unequal Angles**, and **Building-Corner Partial-Aperture Multipath**) against **5G Far-Field DFT**, **Exact Geometric Spherical Conjugate (`FP64`)**, and **Full-CSI Regularized Zero-Forcing (`RZF/MMSE`, `FP64`)**.

---

## Measured Digital Hardware vs. Simulated Wireless Channel Scorecard

### A. Live Physical AUP-ZU3 (`XCZU3EG`) Digital Accelerator Measurements (`04_fpga_hil/`)

| Hardware Metric | Measured / Post-Route Value | Verification Evidence |
| :--- | :--- | :--- |
| **Target FPGA & Live Silicon ID** | `xczu3eg-sfvc784-2-e` (`CSU_IDCODE = 0x14710093`) | [uart_com7_nearfield_live.log](04_fpga_hil/export/uart_com7_nearfield_live.log), [jtag_chain_targets_live.log](04_fpga_hil/export/jtag_chain_targets_live.log) |
| **Validated Implementation Clock** | **`177.776 MHz`** (`WNS = +1.305 ns`, `WHS = +0.022 ns`) | [timing_post_impl.rpt](04_fpga_hil/export/timing_post_impl.rpt) *(Est. slack upper bound: `231.5 MHz`)* |
| **PL Resource Utilization** | `619` LUTs (`178` core) · `658` FFs · `4` `DSP48E2` · `1` BRAM | [utilization_post_impl.rpt](04_fpga_hil/export/utilization_post_impl.rpt) |
| **Vivado Vectorless Power Estimate** | `1.475 W` total (`1.162 W` dyn / `0.313 W` static) | [power_post_impl.rpt](04_fpga_hil/export/power_post_impl.rpt) *(software estimate, not rail-probed)* |
| **Internal PL Core 64-Tile Latency** | **`69` PL clocks = `0.3881 µs`** (`2,576,656` vectors/s core rate) | Cycle counter `NF_CYCLES` (`0x8000_000C`) |
| **PS→PL AXI Dispatch + PL Compute** | **`1.16 µs`/beam** (`858,516` PL-resident updates/s) | Live ARMv8 `CNTPCT_EL0` (`33,333,000 Hz`) |
| **End-to-End PS↔PL AXI + 64-Word Read** | **`21.80 µs`/beam** (`45,864` full CPU readouts/s, `29071` A53 cycles) | Live ARMv8 `CNTPCT_EL0` & `PMCCNTR_EL0` |
| **Bit-Exact Silicon Verification** | **`0 / 69,120` mismatches** (`5,120` JTAG readback + `64,000` LFSR stress, `CRC32 = 0xFEEC720F`) | [fpga_silicon_wre_80x64.csv](04_fpga_hil/export/fpga_silicon_wre_80x64.csv), [verify_project4_integrity.py](tests/verify_project4_integrity.py) |

### B. Simulated Electromagnetic & 256-Radiator Sionna RT Wireless Channel Results (`01_hfss` – `03_simulink`)

| Simulation Domain | Model / Configuration | Simulated Quantitative Result |
| :--- | :--- | :--- |
| **8-Port (`2`-Tile) HFSS Subarray** | `30-mil` RO4350B, `12 mm` patch / `48 mm` tile pitch (`15.0 GHz`) | Interior **`|S₄₄| = -19.95 dB`**, `12 mm` seam **`|S₅₄| = -20.54 dB`**, `48 mm` corporate tile-to-tile **`|S_BA^tile| = -35.76 dB`**, passivity $\sigma_{\max}(\mathbf{S}_8) = 0.2448$ |
| **Regime A: Collinear Range Multiplexing** | `20` snapshots, $|\theta_1 - \theta_2| < 0.25^\circ$, $r_1 \in [7.5, 13\text{ m}]$, $r_2 \in [27, 39\text{ m}]$ | Simulated UE1 SINR **`-0.07 → +11.54 dB`** (`+11.61 dB`); Sum SE **`1.97 → 8.55 bit/s/Hz` (`4.34×`)** vs. Exact Spherical **`9.82`** & Full-CSI RZF **`42.14 bit/s/Hz`** |
| **All-40 Multi-Regime Benchmark** | Collinear (`20`) + Crossing Angles (`12`) + Building-Corner (`8`) | Simulated Median Sum SE: Far-Field **`2.00`** · FPGA Fresnel **`8.55`** · Exact Spherical **`9.98`** · Full-CSI RZF **`42.26 bit/s/Hz`** |
| **Fresnel vs. Exact Spherical (`r >= 8 m`)** | `3.024 m` tile span (`256` coupled radiators, `6..45 m` sweep) | Max edge phase error **`22.58°`**; FPGA Q1.14 Fresnel vs. FP64 Exact Spherical focal gain loss **`<= 0.054 dB`** |
| **Multi-User MIMO 64-QAM Baseband** | Dual Gray-coded bitstreams through $\mathbf{H}_{\text{eff}}[s]$ (`36,000` bits) | Simulated UE1 EVM **`99.8% → 18.64%`**; True Gray-coded BER **`0.4047 → 0.17397`** |

---

## Stage 1 — Ansys HFSS 2025 R2: 8-Port (`2`-Tile) Subarray & Corporate Super-Port Reduction

![Ansys HFSS 15 GHz 8-Port 2-Tile XL-MIMO Subarray](05_figures/fig1_hfss_15ghz_xlmimo_subarray.png)

## Stage 2 — NVIDIA Sionna RT 2.2.1: 256-Radiator Coupled 3D Near-Field Focal Isolation

![Sionna RT 256-Radiator 3D Focal Spot Isolation](05_figures/fig2_sionna_3d_focal_spot_isolation.png)

## Stage 3 — Simulink HDL Coder RTL, 3-Regime RZF/Spherical Benchmark & MIMO Gray-BER

![Simulink HDL Coder & Multi-Regime Benchmark](05_figures/fig3_simulink_hdl_polar_precoder.png)

## Stage 4 — Live Physical Real Digital AUP-ZU3 (`XCZU3EG`, `COM7`) Digital Accelerator HIL

![Live AUP-ZU3 Silicon Digital Accelerator Verification](05_figures/fig4_aup_zu3_silicon_nearfield_hil.png)

## Stage 5 — Scientific Validation: Fresnel vs. Exact Spherical (`6–45 m`) & Bit-Width Tradeoff

![Fresnel vs Exact Spherical Accuracy & Hardware Bit-Width Tradeoff](05_figures/fig5_scientific_validation_fresnel_bitwidth.png)

---

## Clean-Clone Reproducibility (No HFSS License Required for Stages 2–5 & Audit Tests)

All full-wave Ansys HFSS 8-port and corporate 2-tile Touchstone datasets ([xlmimo_8port_2tile_15GHz.s8p](01_hfss_nearfield/export/xlmimo_8port_2tile_15GHz.s8p), [xlmimo_2tile_superport_15GHz.s2p](01_hfss_nearfield/export/xlmimo_2tile_superport_15GHz.s2p)), ray-traced `40×2×64` MIMO channel matrices ([channel_H_eff_40x2x64_ri.csv](02_sionna_nearfield/export/channel_H_eff_40x2x64_ri.csv)), and live AUP-ZU3 silicon JTAG readback vectors ([fpga_silicon_wre_80x64.csv](04_fpga_hil/export/fpga_silicon_wre_80x64.csv)) are committed directly as compact ASCII files:

```bash
# Run independent physics, passivity, Fresnel accuracy, RTL arithmetic & silicon readback audit:
python tests/verify_project4_integrity.py

# Re-run 256-radiator Sionna RT 2.2.1 ray-tracing directly from committed .s8p Touchstone (no HFSS needed):
python 02_sionna_nearfield/run_sionna_nearfield.py
```
