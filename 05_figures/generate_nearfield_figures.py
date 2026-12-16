"""
Stage 5 (Project #4) — Generate 5 IEEE Publication-Grade 300-DPI Figures for
6G Upper-Midband FR3 (15.0 GHz) Radiating Near-Field XL-MIMO Digital Accelerator &
256-Radiator / 64-Tile Electromagnetic-to-Silicon Study:
  1. `fig1_hfss_15ghz_xlmimo_subarray.png`: 8-Port (2-Tile) Ansys HFSS S-parameters, corporate tile super-port coupling, active scan & 64-tile MC ROM.
  2. `fig2_sionna_3d_focal_spot_isolation.png`: 256-radiator coupled 2D XY focal maps (5G Far-Field collision vs 6G UE1 focus vs 6G UE2 focus).
  3. `fig3_simulink_hdl_polar_precoder.png`: Simulink `NearField_Focus_DUT`, 3-regime 5-precoder sum-SE benchmark (DFT vs Fresnel FPGA vs Exact Spherical vs RZF), and true MIMO channel 64-QAM Gray-BER constellations.
  4. `fig4_aup_zu3_silicon_nearfield_hil.png`: Live AUP-ZU3 silicon spherical phase curvature, collinear SINR separation, and disciplined FPGA digital accelerator scorecard (core latency vs end-to-end AXI latency + 69,120 silicon weights).
  5. `fig5_scientific_validation_fresnel_bitwidth.png`: Fresnel vs Exact Geometric Spherical phase/gain error across 6-45 m & fixed-point bit-width precision tradeoff (2..10 bits vs FP64).
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.2,
    "axes.titlesize": 10.2,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.2,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "figure.dpi": 300,
})


def load_csv(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8") as fp:
        return list(csv.DictReader(fp))


def make_fig1() -> None:
    sp = load_csv(ROOT / "01_hfss_nearfield" / "export" / "hfss_xlmimo_sparameters.csv")
    sc = load_csv(ROOT / "01_hfss_nearfield" / "export" / "hfss_active_scan_15GHz.csv")
    rm = load_csv(ROOT / "02_sionna_nearfield" / "export" / "hfss_mc_rom64_sincos256.csv")
    hf = json.loads((ROOT / "01_hfss_nearfield" / "export" / "hfss_nearfield_summary.json").read_text(encoding="utf-8"))

    f_ghz  = np.array([float(r["freq_ghz"]) for r in sp])
    s44    = np.array([float(r["s44_interior_db"]) for r in sp])
    s54    = np.array([float(r["s54_seam_12mm_db"]) for r in sp])
    s64    = np.array([float(r["s64_24mm_db"]) for r in sp])
    st_mut = np.array([float(r["stile_mutual_48mm_db"]) for r in sp])

    th_deg  = np.array([float(r["scan_angle_deg"]) for r in sc])
    act_e   = np.array([float(r["active_s44_elem_db"]) for r in sc])
    act_t   = np.array([float(r["active_stile_db"]) for r in sc])
    g_tile4 = np.array([float(r["embedded_tile4_gain_dbi"]) for r in sc])
    mc_deg  = np.array([int(r["mc_lut_s16"]) * 360.0 / 65536.0 for r in rm[:64]])

    fig, axes = plt.subplots(1, 3, figsize=(14.6, 4.4))

    axes[0].axvspan(14.80, 15.20, color="#00a896", alpha=0.14, label="400 MHz FR3 Band")
    axes[0].plot(f_ghz, s44, color="#0077b6", lw=2.3, label=r"$|S_{44}|$ Interior Match")
    axes[0].plot(f_ghz, s54, color="#d62828", lw=2.0, label=r"$|S_{54}|$ Seam ($12\,$mm)")
    axes[0].plot(f_ghz, s64, color="#f77f00", lw=1.7, label=r"$|S_{64}|$ 2nd ($24\,$mm)")
    axes[0].plot(f_ghz, st_mut, "--", color="#6a4c93", lw=2.1, label=r"$|S_{BA}^{\mathrm{tile}}|$ Tile-Tile ($48\,$mm)")
    axes[0].set_title("(a) HFSS 8-Port (2-Tile) & Corporate Super-Port")
    axes[0].set_xlabel("Frequency (GHz)")
    axes[0].set_ylabel("Magnitude (dB)")
    axes[0].legend(loc="lower left", fontsize=7.4)

    ax2 = axes[1]
    ax2.plot(th_deg, act_e, color="#0077b6", lw=2.1, label=r"Active $|S_{44,\mathrm{act}}|$ (Elem)")
    ax2.plot(th_deg, act_t, "--", color="#1d3557", lw=1.9, label=r"Active $|S_{\mathrm{tile,act}}|$ (4-Patch)")
    ax2.axhline(-10.0, color="#d62828", ls=":", lw=1.3, label="-10 dB Match")
    ax2_r = ax2.twinx()
    ax2_r.plot(th_deg, g_tile4, color="#2a9d8f", lw=2.0, ls="-.", label="4-Patch Tile Gain (dBi)")
    ax2_r.set_ylabel("4-Patch Tile Realized Gain (dBi)", color="#2a9d8f")
    ax2.set_title("(b) 15.0 GHz Active Scan & 4-Patch Subarray Factor")
    ax2.set_xlabel("Azimuth Scan Angle (deg)")
    ax2.set_ylabel("Active Return Loss (dB)", color="#0077b6")
    ax2.legend(loc="lower center", fontsize=7.3)

    axes[2].plot(np.arange(64), mc_deg, "o-", ms=3.0, lw=1.6, color="#7209b7")
    axes[2].set_title(f"(c) 64-Tile MC Trim ROM (Passivity $\\sigma_{{\\max}}={hf['passivity_sigma_max_s256x256']:.3f}<1$)")
    axes[2].set_xlabel("Corporate Tile Index k (0 .. 63)")
    axes[2].set_ylabel("Edge-Coupling Phase Trim (deg)")

    fig.tight_layout()
    fig.savefig(HERE / "fig1_hfss_15ghz_xlmimo_subarray.png", dpi=300)
    plt.close(fig)


def make_fig2() -> None:
    npz = np.load(ROOT / "02_sionna_nearfield" / "export" / "sionna_nearfield_15GHz.npz")
    xg, yg = npz["xg"], npz["yg"]
    m_ff, m_nf1, m_nf2 = npz["map_ff_db"], npz["map_nf1_db"], npz["map_nf2_db"]
    s_rep = int(npz["rep_snap"])

    snaps = load_csv(ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv")
    sr = snaps[s_rep]
    r1, r2 = float(sr["range_ue1_m"]), float(sr["range_ue2_m"])
    th1, th2 = np.deg2rad(float(sr["theta_ue1_deg"])), np.deg2rad(float(sr["theta_ue2_deg"]))
    x1, y1 = r1 * np.sin(th1), r1 * np.cos(th1)
    x2, y2 = r2 * np.sin(th2), r2 * np.cos(th2)

    vmax = float(np.max(m_nf1))
    vmin = vmax - 32.0
    extent = [xg[0], xg[-1], yg[0], yg[-1]]

    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.6))
    panels = [
        (m_ff,  "(a) 5G Far-Field Planar DFT (Collinear Collision)"),
        (m_nf1, f"(b) 6G Fresnel Focus on UE1 (r={r1:.1f} m Spot)"),
        (m_nf2, f"(c) 6G Fresnel Focus on UE2 (r={r2:.1f} m, Spares UE1)"),
    ]
    for ax, (mp, title) in zip(axes, panels):
        im = ax.imshow(mp, origin="lower", aspect="auto", extent=extent, cmap="turbo", vmin=vmin, vmax=vmax)
        ax.scatter([x1], [y1], s=85, c="white", edgecolors="black", lw=1.6, zorder=5, label=f"UE1 ({r1:.1f} m)")
        ax.scatter([x2], [y2], s=85, marker="s", c="#ffbe0b", edgecolors="black", lw=1.6, zorder=5, label=f"UE2 ({r2:.1f} m)")
        ax.set_title(title)
        ax.set_xlabel("Cross-Range x (m)")
        ax.set_ylabel("Down-Range Distance r (m)")
        ax.legend(loc="upper right", fontsize=7.8)
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03, label="256-Radiator Coupled Gain (dB)")

    fig.tight_layout()
    fig.savefig(HERE / "fig2_sionna_3d_focal_spot_isolation.png", dpi=300)
    plt.close(fig)


def make_fig3() -> None:
    snaps = load_csv(ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv")
    qam   = load_csv(ROOT / "03_simulink_rtl" / "export" / "nearfield_64qam_constellation.csv")
    sim_s = json.loads((ROOT / "03_simulink_rtl" / "export" / "simulink_nearfield_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(1, 3, figsize=(14.6, 4.6))

    dut_png = ROOT / "03_simulink_rtl" / "export" / "simulink_nf_dut.png"
    if dut_png.exists():
        axes[0].imshow(plt.imread(str(dut_png)))
        axes[0].axis("off")
    axes[0].set_title("(a) Simulink HDL Coder `NearField_Focus_DUT`")

    idx   = [int(r["snap_idx"]) for r in snaps]
    se_zf = [float(r["sum_se_fullcsi_rzf_bpshz"]) for r in snaps]
    se_ex = [float(r["sum_se_exact_spherical_bpshz"]) for r in snaps]
    se_hw = [float(r["sum_se_nearfield_fpga_bpshz"]) for r in snaps]
    se_ff = [float(r["sum_se_farfield_bpshz"]) for r in snaps]

    axes[1].axvspan(0, 19.5, color="#e0fbfc", alpha=0.55, label="A: Collinear")
    axes[1].axvspan(19.5, 31.5, color="#fff3b0", alpha=0.35, label="B: Crossing")
    axes[1].axvspan(31.5, 39, color="#ffd6a5", alpha=0.35, label="C: Corner")
    axes[1].plot(idx, se_zf, ":", color="#1d3557", lw=2.0, label="Full-CSI RZF/MMSE (FP64)")
    axes[1].plot(idx, se_ex, "--", color="#2a9d8f", lw=2.0, label="Exact Spherical Conj. (FP64)")
    axes[1].plot(idx, se_hw, color="#0077b6", lw=2.2, label="FPGA Fresnel + HFSS MC (Q1.14)")
    axes[1].plot(idx, se_ff, color="#d62828", lw=1.9, label="5G Far-Field Planar DFT")
    axes[1].set_title("(b) Simulated 3-Regime Multi-Precoder Sum SE")
    axes[1].set_xlabel("256-Radiator Sionna RT Snapshot (0 .. 39)")
    axes[1].set_ylabel("Simulated Sum SE (bit/s/Hz)")
    axes[1].legend(loc="lower right", fontsize=6.8, ncol=2)

    axes[2].scatter([float(r["ff_I"]) for r in qam[:450]], [float(r["ff_Q"]) for r in qam[:450]],
                    s=9, alpha=0.28, color="#d62828",
                    label=f"Far-Field (BER={sim_s['farfield_64qam_gray_ber']:.3f}, EVM={sim_s['farfield_64qam_evm_pct']:.0f}%)")
    axes[2].scatter([float(r["nf_I"]) for r in qam[:600]], [float(r["nf_Q"]) for r in qam[:600]],
                    s=8, alpha=0.55, color="#0077b6",
                    label=f"Near-Field (BER={sim_s['nearfield_64qam_gray_ber']:.4f}, EVM={sim_s['nearfield_64qam_evm_pct']:.1f}%)")
    axes[2].set_title("(c) MIMO Channel 64-QAM & True Gray-Coded BER")
    axes[2].set_xlabel("In-Phase (I)")
    axes[2].set_ylabel("Quadrature (Q)")
    axes[2].set_xlim(-1.5, 1.5)
    axes[2].set_ylim(-1.5, 1.5)
    axes[2].set_aspect("equal", "box")
    axes[2].legend(loc="upper right", fontsize=7.2)

    fig.tight_layout()
    fig.savefig(HERE / "fig3_simulink_hdl_polar_precoder.png", dpi=300)
    plt.close(fig)


def make_fig4() -> None:
    snaps  = load_csv(ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv")
    sil_re = np.loadtxt(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_wre_80x64.csv", delimiter=",")
    sil_im = np.loadtxt(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_wim_80x64.csv", delimiter=",")
    hil    = json.loads((ROOT / "04_fpga_hil" / "export" / "hardware_hil_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(1, 3, figsize=(14.6, 4.5))

    # Broadside collinear snapshot s=10 (beams 20 & 21)
    ph_ue1 = np.unwrap(np.angle(sil_re[20] + 1j * sil_im[20])) * 180.0 / np.pi
    ph_ue2 = np.unwrap(np.angle(sil_re[21] + 1j * sil_im[21])) * 180.0 / np.pi
    ph_ue1 -= ph_ue1[32]
    ph_ue2 -= ph_ue2[32]
    cols = np.arange(64)
    axes[0].plot(cols, ph_ue1, "o-", ms=3, lw=1.9, color="#e63946", label="AUP-ZU3 UE1 Weights (Near)")
    axes[0].plot(cols, ph_ue2, "s-", ms=3, lw=1.9, color="#0077b6", label="AUP-ZU3 UE2 Weights (Mid)")
    axes[0].set_title("(a) Live Silicon Fresnel Phase Across 64 Tiles")
    axes[0].set_xlabel("Corporate Tile Index k (0 .. 63)")
    axes[0].set_ylabel("Unwrapped Silicon Weight Phase (deg)")
    axes[0].legend(loc="best", fontsize=7.8)

    col_snaps = [r for r in snaps if r["scenario"] == "collinear_same_angle"]
    idx = [int(r["snap_idx"]) for r in col_snaps]
    axes[1].plot(idx, [float(r["sinr1_nearfield_fpga_db"]) for r in col_snaps], color="#e63946", lw=2.1, label="UE1 SINR (Sim. Channel + FPGA W)")
    axes[1].plot(idx, [float(r["sinr2_nearfield_fpga_db"]) for r in col_snaps], color="#0077b6", lw=2.1, label="UE2 SINR (Sim. Channel + FPGA W)")
    axes[1].plot(idx, [float(r["sinr1_farfield_db"]) for r in col_snaps], "--", color="#9d0208", lw=1.5, label="UE1 SINR (Sim. Far-Field DFT)")
    axes[1].plot(idx, [float(r["sinr2_farfield_db"]) for r in col_snaps], "--", color="#023e8a", lw=1.5, label="UE2 SINR (Sim. Far-Field DFT)")
    axes[1].set_title("(b) Simulated Collinear SINR (Using Silicon Weights)")
    axes[1].set_xlabel("Collinear Trajectory Snapshot (0 .. 19)")
    axes[1].set_ylabel("Simulated Downlink SINR (dB)")
    axes[1].legend(loc="best", fontsize=7.2)

    axes[2].axis("off")
    card = [
        "LIVE AUP-ZU3 DIGITAL ACCELERATOR SCORECARD",
        "(Digital Weight Gen Only; No OTA 15 GHz RF TX)",
        "----------------------------------------------",
        f"Device / IDCODE : XCZU3EG ({hil['zynqmp_csu_idcode']})",
        f"Validated Clock : {hil['validated_pl_clock_mhz']:.2f} MHz (Est Fmax {hil['timing_slack_estimated_fmax_mhz']:.0f} MHz)",
        f"Post-Route Slack: WNS +{hil['post_route_wns_ns']:.3f} ns | WHS +{hil['post_route_whs_ns']:.3f} ns",
        f"CLB LUTs / FFs  : {hil['system_clb_luts']} ({hil['system_clb_luts_pct']}%) / {hil['system_clb_ffs']} ({hil['system_clb_ffs_pct']}%)",
        f"DSP48E2 / BRAM  : {hil['system_dsp48e2']} DSPs / {hil['system_bram_tiles']} BRAM (Est {hil['vivado_vectorless_power_est_total_w']:.2f} W)",
        f"PL Core Latency : {hil['internal_pl_core_cycles']} clks = {hil['internal_pl_core_64col_latency_us']:.3f} us (Core Gen)",
        f"PS->PL Dispatch : {hil['measured_ps_pl_axi_dispatch_compute_us']:.2f} us ({hil['measured_ps_pl_dispatch_updates_per_sec']:,} upd/s)",
        f"E2E AXI+Readout : {hil['measured_e2e_axi_write_compute_64word_read_us']:.2f} us ({hil['measured_e2e_ps_pl_beam_updates_per_sec']:,} upd/s)",
        f"Silicon Weights : {hil['total_complex_weights_verified_on_silicon']:,} (5,120 Traj + 64k Stress)",
        f"Bit Mismatches  : 0 / {hil['total_complex_weights_verified_on_silicon']:,} (CRC {hil['stress_64000weight_crc32_silicon']})",
    ]
    axes[2].text(
        0.02, 0.96, "\n".join(card),
        va="top", ha="left", family="monospace", fontsize=8.3,
        bbox=dict(boxstyle="round,pad=0.55", facecolor="#f1faee", edgecolor="#1d3557", lw=1.5),
    )
    axes[2].set_title("(c) Live AUP-ZU3 Silicon HIL Measurements")

    fig.tight_layout()
    fig.savefig(HERE / "fig4_aup_zu3_silicon_nearfield_hil.png", dpi=300)
    plt.close(fig)


def make_fig5() -> None:
    fr = load_csv(ROOT / "02_sionna_nearfield" / "export" / "fresnel_vs_exact_spherical_6to45m.csv")
    bw = load_csv(ROOT / "02_sionna_nearfield" / "export" / "fpga_bitwidth_tradeoff.csv")
    sio = json.loads((ROOT / "02_sionna_nearfield" / "export" / "sionna_nearfield_summary.json").read_text(encoding="utf-8"))

    fr0 = [r for r in fr if float(r["theta_deg"]) == 0.0]
    fr6 = [r for r in fr if float(r["theta_deg"]) == 6.0]

    fig, axes = plt.subplots(1, 3, figsize=(14.6, 4.4))

    r0 = [float(r["range_m"]) for r in fr0]
    axes[0].plot(r0, [float(r["max_edge_phase_err_deg"]) for r in fr0], color="#d62828", lw=2.2, label=r"Max Edge $|\Delta\phi|$ ($\theta=0^\circ$)")
    axes[0].plot(r0, [float(r["rms_phase_err_deg"]) for r in fr0], "--", color="#0077b6", lw=2.0, label=r"Aperture RMS $\Delta\phi$ ($\theta=0^\circ$)")
    axes[0].plot([float(r["range_m"]) for r in fr6], [float(r["max_edge_phase_err_deg"]) for r in fr6], "-.", color="#f77f00", lw=1.8, label=r"Max Edge $|\Delta\phi|$ ($\theta=6^\circ$)")
    axes[0].axvline(7.5, color="#2a9d8f", ls=":", lw=1.4, label="Min UE1 Range (7.5 m)")
    axes[0].set_title("(a) 2nd-Order Fresnel vs Exact Spherical Phase Error")
    axes[0].set_xlabel("Focal Distance r (m) [3.024 m Aperture]")
    axes[0].set_ylabel("Phase Approximation Error (deg)")
    axes[0].legend(loc="upper right", fontsize=7.5)

    axes[1].plot(r0, [float(r["fpga_vs_exact_gain_delta_db"]) for r in fr0], "o-", ms=3.0, color="#0077b6", lw=2.0, label=r"FPGA Q1.14 Fresnel vs Exact ($\theta=0^\circ$)")
    axes[1].plot([float(r["range_m"]) for r in fr6], [float(r["fpga_vs_exact_gain_delta_db"]) for r in fr6], "s--", ms=3.0, color="#2a9d8f", lw=1.8, label=r"FPGA Q1.14 Fresnel vs Exact ($\theta=6^\circ$)")
    axes[1].axhline(0.0, color="black", lw=1.0, alpha=0.5)
    axes[1].axvline(7.5, color="#d62828", ls=":", lw=1.4, label="Operating Range >= 7.5 m")
    axes[1].set_title("(b) FPGA Fixed-Point Fresnel vs Exact Focal Gain")
    axes[1].set_xlabel("Focal Distance r (m)")
    axes[1].set_ylabel("Focal Array Gain Delta (dB)")
    axes[1].legend(loc="lower right", fontsize=7.5)

    bits = [int(r["phase_lut_bits"]) for r in bw]
    se_c = [float(r["median_sum_se_collinear_bpshz"]) for r in bw]
    se_a = [float(r["median_sum_se_all40_bpshz"]) for r in bw]
    axes[2].plot(bits, se_c, "o-", ms=6, lw=2.2, color="#0077b6", label="Collinear Regime Sum SE")
    axes[2].plot(bits, se_a, "s--", ms=5, lw=2.0, color="#2a9d8f", label="All-40 Multi-Regime Sum SE")
    axes[2].axhline(sio["simulated_collinear_sum_se_exact_spherical_bpshz"], color="#d62828", ls=":", lw=1.6, label="FP64 Exact Spherical Ref")
    axes[2].axvline(8, color="#7209b7", ls="-.", lw=1.5, label="AUP-ZU3 Hardware (8-bit LUT)")
    axes[2].set_title("(c) Hardware Phase-LUT Word-Length Tradeoff")
    axes[2].set_xlabel("Phase-ROM Address Word Length (bits)")
    axes[2].set_ylabel("Simulated Median Sum SE (bit/s/Hz)")
    axes[2].set_xticks(bits)
    axes[2].legend(loc="lower right", fontsize=7.3)

    fig.tight_layout()
    fig.savefig(HERE / "fig5_scientific_validation_fresnel_bitwidth.png", dpi=300)
    plt.close(fig)


def main() -> None:
    make_fig1()
    make_fig2()
    make_fig3()
    make_fig4()
    make_fig5()
    print("[Stage 5 — Project #4] Generated all 5 300-DPI IEEE figures in 05_figures/", flush=True)


if __name__ == "__main__":
    main()
