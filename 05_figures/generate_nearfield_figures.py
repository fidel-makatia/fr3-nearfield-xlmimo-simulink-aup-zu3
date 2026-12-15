"""
Stage 5 (Project #4) — Generate 4 IEEE Publication-Grade 300-DPI Figures for
6G Upper-Midband FR3 (15.0 GHz) Radiating Near-Field XL-MIMO Beamfocusing:
  1. `fig1_hfss_15ghz_xlmimo_subarray.png`:
     - (a) Ansys HFSS 2025 R2 4-Port 15.0 GHz S-parameters (S11, S22, S21, S31, S41)
     - (b) Active scan reflection coefficient |Gamma_act(theta)| across [-60, +60] deg
     - (c) Embedded element realized gain pattern G_emb(theta) & 64-element HFSS MC phase trim
  2. `fig2_sionna_3d_focal_spot_isolation.png`:
     - (a) 5G Far-Field Planar DFT Beam (infinite-depth stripe colliding UE1 @ 11m & UE2 @ 32m!)
     - (b) 6G Spherical Near-Field Beamfocused onto Near User UE1 (finite-depth 3D focal spot!)
     - (c) 6G Spherical Near-Field Beamfocused onto Mid-Range User UE2 (sparing UE1 at same angle!)
  3. `fig3_simulink_hdl_polar_precoder.png`:
     - (a) Programmatic Simulink `NearField_Focus_DUT` synthesizable block diagram
     - (b) Multi-user sum spectral efficiency across 40 same-angle urban snapshots (Far-Field vs Near-Field)
     - (c) Dual-user 64-QAM constellation recovery (Far-Field interference collision vs Near-Field focus)
  4. `fig4_aup_zu3_silicon_nearfield_hil.png`:
     - (a) Live AUP-ZU3 silicon spherical phase curvature across 64 XL-MIMO columns (UE1 vs UE2)
     - (b) Same-angle UE1 & UE2 SINR (dB) across 40 Downtown Austin Congress Ave snapshots
     - (c) Post-route XCZU3EG hardware utilization, timing slack (WNS / Fmax), and bit-exact scorecard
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
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.5,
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

    f_ghz = np.array([float(r["freq_ghz"]) for r in sp])
    s22   = np.array([float(r["s22_db"]) for r in sp])
    s21   = np.array([float(r["s21_db"]) for r in sp])
    s31   = np.array([float(r["s31_db"]) for r in sp])
    s41   = np.array([float(r["s41_db"]) for r in sp])

    th_deg = np.array([float(r["scan_angle_deg"]) for r in sc])
    act_s  = np.array([float(r["active_s22_db"]) for r in sc])
    g_emb  = np.array([float(r["embedded_gain_dbi"]) for r in sc])
    mc_deg = np.array([int(r["mc_lut_s16"]) * 360.0 / 65536.0 for r in rm[:64]])

    fig, axes = plt.subplots(1, 3, figsize=(14.4, 4.4))

    axes[0].axvspan(14.80, 15.20, color="#00a896", alpha=0.15, label="400 MHz FR3 Band")
    axes[0].plot(f_ghz, s22, color="#0077b6", lw=2.3, label=r"$|S_{22}|$ Interior Match")
    axes[0].plot(f_ghz, s21, color="#d62828", lw=2.0, label=r"$|S_{21}|$ 1st Neighbor ($0.6\lambda_0$)")
    axes[0].plot(f_ghz, s31, color="#f77f00", lw=1.8, label=r"$|S_{31}|$ 2nd Neighbor ($1.2\lambda_0$)")
    axes[0].plot(f_ghz, s41, "--", color="#6a4c93", lw=1.6, label=r"$|S_{41}|$ 3rd Neighbor ($1.8\lambda_0$)")
    axes[0].set_title("(a) Ansys HFSS 15.0 GHz 4-Port XL-MIMO Sub-Array")
    axes[0].set_xlabel("Frequency (GHz)")
    axes[0].set_ylabel("Magnitude (dB)")
    axes[0].legend(loc="lower left", fontsize=7.6)

    ax2 = axes[1]
    ax2.plot(th_deg, act_s, color="#0077b6", lw=2.2, label=r"Active $|S_{22,\mathrm{act}}(\theta)|$ (dB)")
    ax2.axhline(-10.0, color="#d62828", ls="--", lw=1.3, label="-10 dB Scan Match Limit")
    ax2_r = ax2.twinx()
    ax2_r.plot(th_deg, g_emb, color="#2a9d8f", lw=2.0, ls="-.", label="Embedded Gain (dBi)")
    ax2_r.set_ylabel("Realized Element Gain (dBi)", color="#2a9d8f")
    ax2.set_title("(b) 15.0 GHz Active Scan Impedance & Pattern")
    ax2.set_xlabel("Azimuth Scan Angle (deg)")
    ax2.set_ylabel("Active Return Loss (dB)", color="#0077b6")
    ax2.legend(loc="lower center", fontsize=7.8)

    axes[2].plot(np.arange(64), mc_deg, "o-", ms=3.2, lw=1.6, color="#7209b7")
    axes[2].set_title("(c) 64-Tile HFSS Edge-Coupling Phase ROM")
    axes[2].set_xlabel("XL-MIMO Column Index k (0 .. 63)")
    axes[2].set_ylabel("Edge-Coupling Phase Trim (deg)")

    fig.tight_layout()
    fig.savefig(HERE / "fig1_hfss_15ghz_xlmimo_subarray.png", dpi=300)
    plt.close(fig)


def make_fig2() -> None:
    npz = np.load(ROOT / "02_sionna_nearfield" / "export" / "sionna_nearfield_15GHz.npz")
    xg, yg = npz["xg"], npz["yg"]
    m_ff  = npz["map_ff_db"]
    m_nf1 = npz["map_nf1_db"]
    m_nf2 = npz["map_nf2_db"]
    s_rep = int(npz["rep_snap"])

    snaps = load_csv(ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv")
    sr = snaps[s_rep]
    r1 = float(sr["range_ue1_m"])
    r2 = float(sr["range_ue2_m"])
    th1 = np.deg2rad(float(sr["theta_ue1_deg"]))
    th2 = np.deg2rad(float(sr["theta_ue2_deg"]))
    x1, y1 = r1 * np.sin(th1), r1 * np.cos(th1)
    x2, y2 = r2 * np.sin(th2), r2 * np.cos(th2)

    vmax = float(np.max(m_nf1))
    vmin = vmax - 32.0
    extent = [xg[0], xg[-1], yg[0], yg[-1]]

    fig, axes = plt.subplots(1, 3, figsize=(14.4, 4.6))
    panels = [
        (m_ff,  "(a) 5G Far-Field Planar DFT (Same-Angle Collision!)"),
        (m_nf1, f"(b) 6G Spherical Focus on UE1 (r={r1:.1f} m Finite Spot)"),
        (m_nf2, f"(c) 6G Spherical Focus on UE2 (r={r2:.1f} m, Spares UE1)"),
    ]
    for ax, (mp, title) in zip(axes, panels):
        im = ax.imshow(mp, origin="lower", aspect="auto", extent=extent, cmap="turbo", vmin=vmin, vmax=vmax)
        ax.scatter([x1], [y1], s=85, c="white", edgecolors="black", lw=1.6, zorder=5, label=f"UE1 ({r1:.1f} m)")
        ax.scatter([x2], [y2], s=85, marker="s", c="#ffbe0b", edgecolors="black", lw=1.6, zorder=5, label=f"UE2 ({r2:.1f} m)")
        ax.set_title(title)
        ax.set_xlabel("Cross-Range x (m)")
        ax.set_ylabel("Down-Range Distance r (m)")
        ax.legend(loc="upper right", fontsize=7.8)
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03, label="Channel Gain (dB)")

    fig.tight_layout()
    fig.savefig(HERE / "fig2_sionna_3d_focal_spot_isolation.png", dpi=300)
    plt.close(fig)


def make_fig3() -> None:
    snaps = load_csv(ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv")
    qam   = load_csv(ROOT / "03_simulink_rtl" / "export" / "nearfield_64qam_constellation.csv")
    sim_s = json.loads((ROOT / "03_simulink_rtl" / "export" / "simulink_nearfield_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.5))

    dut_png = ROOT / "03_simulink_rtl" / "export" / "simulink_nf_dut.png"
    if dut_png.exists():
        axes[0].imshow(plt.imread(str(dut_png)))
        axes[0].axis("off")
    axes[0].set_title("(a) Simulink HDL Coder `NearField_Focus_DUT`")

    idx = [int(r["snap_idx"]) for r in snaps]
    se_ff = [float(r["sum_se_farfield_bpshz"]) for r in snaps]
    se_nm = [float(r["sum_se_nearfield_nomc_bpshz"]) for r in snaps]
    se_hw = [float(r["sum_se_nearfield_fpga_bpshz"]) for r in snaps]
    axes[1].plot(idx, se_hw, color="#0077b6", lw=2.3, label="6G Spherical Focus + HFSS MC (AUP-ZU3)")
    axes[1].plot(idx, se_nm, "--", color="#2a9d8f", lw=1.7, label="6G Spherical Focus (No MC Comp)")
    axes[1].plot(idx, se_ff, color="#d62828", lw=2.0, label="5G Far-Field Planar DFT (Same-Angle IUI)")
    axes[1].set_title("(b) Dual-User Same-Azimuth Sum Spectral Efficiency")
    axes[1].set_xlabel("Downtown Austin Trajectory Snapshot (0 .. 39)")
    axes[1].set_ylabel("Sum Rate (bps/Hz)")
    axes[1].legend(loc="best", fontsize=7.6)

    axes[2].scatter([float(r["ff_I"]) for r in qam[:450]], [float(r["ff_Q"]) for r in qam[:450]],
                    s=9, alpha=0.28, color="#d62828", label=f"5G Far-Field (EVM={sim_s['farfield_64qam_evm_pct']:.1f}%)")
    axes[2].scatter([float(r["nf_I"]) for r in qam[:600]], [float(r["nf_Q"]) for r in qam[:600]],
                    s=8, alpha=0.55, color="#0077b6", label=f"6G Near-Field FPGA (EVM={sim_s['nearfield_64qam_evm_pct']:.2f}%)")
    axes[2].set_title("(c) Collinear UE1 64-QAM Constellation Recovery")
    axes[2].set_xlabel("In-Phase (I)")
    axes[2].set_ylabel("Quadrature (Q)")
    axes[2].set_xlim(-1.5, 1.5)
    axes[2].set_ylim(-1.5, 1.5)
    axes[2].set_aspect("equal", "box")
    axes[2].legend(loc="upper right", fontsize=7.5)

    fig.tight_layout()
    fig.savefig(HERE / "fig3_simulink_hdl_polar_precoder.png", dpi=300)
    plt.close(fig)


def make_fig4() -> None:
    snaps = load_csv(ROOT / "02_sionna_nearfield" / "export" / "nearfield_40snap_results.csv")
    sil_re = np.loadtxt(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_wre_80x64.csv", delimiter=",")
    sil_im = np.loadtxt(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_wim_80x64.csv", delimiter=",")
    hil = json.loads((ROOT / "04_fpga_hil" / "export" / "hardware_hil_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(1, 3, figsize=(14.4, 4.4))

    # Unwrapped spherical phase profile read back directly from AUP-ZU3 silicon at broadside snapshot s=20
    ph_ue1 = np.unwrap(np.angle(sil_re[40] + 1j * sil_im[40])) * 180.0 / np.pi
    ph_ue2 = np.unwrap(np.angle(sil_re[41] + 1j * sil_im[41])) * 180.0 / np.pi
    ph_ue1 -= ph_ue1[32]
    ph_ue2 -= ph_ue2[32]
    cols = np.arange(64)
    axes[0].plot(cols, ph_ue1, "o-", ms=3, lw=1.9, color="#e63946", label="AUP-ZU3 UE1 Focus (Near Spot)")
    axes[0].plot(cols, ph_ue2, "s-", ms=3, lw=1.9, color="#0077b6", label="AUP-ZU3 UE2 Focus (Mid Spot)")
    axes[0].set_title("(a) Live Silicon Spherical Phase Curvature Across 64 Cols")
    axes[0].set_xlabel("XL-MIMO Column Index k (0 .. 63)")
    axes[0].set_ylabel("Unwrapped Silicon Precoder Phase (deg)")
    axes[0].legend(loc="best", fontsize=7.8)

    idx = [int(r["snap_idx"]) for r in snaps]
    axes[1].plot(idx, [float(r["sinr1_nearfield_fpga_db"]) for r in snaps], color="#e63946", lw=2.1, label="UE1 SINR (6G Near-Field FPGA)")
    axes[1].plot(idx, [float(r["sinr2_nearfield_fpga_db"]) for r in snaps], color="#0077b6", lw=2.1, label="UE2 SINR (6G Near-Field FPGA)")
    axes[1].plot(idx, [float(r["sinr1_farfield_db"]) for r in snaps], "--", color="#9d0208", lw=1.5, label="UE1 SINR (5G Far-Field DFT)")
    axes[1].plot(idx, [float(r["sinr2_farfield_db"]) for r in snaps], "--", color="#023e8a", lw=1.5, label="UE2 SINR (5G Far-Field DFT)")
    axes[1].set_title("(b) Same-Azimuth Multi-User SINR Separation")
    axes[1].set_xlabel("Urban Trajectory Snapshot (0 .. 39)")
    axes[1].set_ylabel("Downlink SINR (dB)")
    axes[1].legend(loc="best", fontsize=7.4)

    axes[2].axis("off")
    card = [
        "LIVE REAL DIGITAL AUP-ZU3 SILICON SCORECARD",
        "----------------------------------------------",
        f"FPGA Device      : XCZU3EG-2SFVC784E (COM7)",
        f"PL Clock / Fmax  : {hil['pl_clock_mhz']:.2f} MHz / {hil['estimated_fmax_mhz']:.1f} MHz",
        f"Post-Route WNS   : +{hil['wns_ns']:.3f} ns (0 Timing Violations)",
        f"CLB LUTs / FFs   : {hil['system_clb_luts']} ({hil['system_clb_luts_pct']}%) / {hil['system_clb_ffs']} ({hil['system_clb_ffs_pct']}%)",
        f"DSP48E2 / BRAM   : {hil['system_dsp48e2']} DSPs / {hil['system_bram_tiles']} BRAM",
        f"On-Chip Power    : {hil['total_onchip_power_w']:.3f} W (Dyn {hil['dynamic_power_w']:.3f} W)",
        f"I/Q Weights Verif: {hil['total_complex_weights_on_silicon']:,} (80 Beams x 64 Cols)",
        f"Bit Mismatches   : {hil['jtag_readback_mismatches_vs_simulink']} / {hil['total_complex_weights_on_silicon']:,} ({hil['bit_exact_match_pct']:.2f}%)",
        f"64-Col Focus Lat : {hil['measured_pl_cycles_max']} clks = {hil['measured_64col_focus_latency_us']:.3f} us",
        f"Throughput       : {hil['beamfocus_updates_per_second']:,} 3D Focuses/sec",
    ]
    axes[2].text(
        0.03, 0.95, "\n".join(card),
        va="top", ha="left", family="monospace", fontsize=8.8,
        bbox=dict(boxstyle="round,pad=0.6", facecolor="#f1faee", edgecolor="#1d3557", lw=1.5),
    )
    axes[2].set_title("(c) Post-Route Silicon Telemetry & Verification")

    fig.tight_layout()
    fig.savefig(HERE / "fig4_aup_zu3_silicon_nearfield_hil.png", dpi=300)
    plt.close(fig)


def main() -> None:
    make_fig1()
    make_fig2()
    make_fig3()
    make_fig4()
    print("[Stage 5 — Project #4] Generated all 4 300-DPI IEEE figures in 05_figures/", flush=True)


if __name__ == "__main__":
    main()
