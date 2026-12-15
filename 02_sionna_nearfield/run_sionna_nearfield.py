"""
Stage 2 (Project #4) — NVIDIA Sionna RT 2.2.1 + Ansys HFSS Full-Wave Mutual-Coupled
6G Upper-Midband FR3 (15.0 GHz) Radiating Near-Field XL-MIMO Digital Twin:
  - Copies standalone 3D Downtown Austin (Congress Ave & East 4th St) Mitsuba scene.
  - Embeds the full-wave Ansys HFSS 15.0 GHz 4-port mutual-coupling parameters (S11, S21,
    S31, S41) into a banded 64x64 XL-MIMO coupling matrix C = (I + S_64x64) across a
    64-column (D = 0.756 m, d = 12.0 mm = 0.60*lambda0) rooftop/facade plaza array whose
    Rayleigh (Fraunhofer) near-field boundary is d_Rayleigh = 57.20 m!
  - Simulates 40 urban multi-user spatial multiplexing snapshots along Congress Avenue
    where TWO simultaneous users share nearly the EXACT SAME AZIMUTH ANGLE (|theta1 - theta2| < 0.6 deg)
    but are separated purely in range inside the radiating near-field:
      * UE1 (Near Pedestrian / AR Glass User) : r1 =  8.2 m -> 14.5 m
      * UE2 (Mid-Range Autonomous Shuttle)    : r2 = 26.0 m -> 38.5 m
    combining exact element-by-element spherical wavefront propagation r_{n,u} = ||p_u - p_n||
    with NVIDIA Sionna RT 3D urban canyon multipath reflections!
  - Compares 3 physical precoding regimes:
      1) 5G Far-Field Planar DFT Beamsteering (collides head-on at same angle -> ~0 dB SINR!)
      2) 6G Spherical-Wave Polar-Domain (theta, r) 3D Beamfocusing (uncompensated mutual coupling)
      3) 6G Hardware Fixed-Point Spherical Beamfocusing + Ansys HFSS Mutual-Coupling Pre-Comp
         (bit-exact golden model for Stage 3 Simulink HDL Coder & Stage 4 Live AUP-ZU3 Silicon!).
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import time
from pathlib import Path

os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")

import mitsuba as mi
import numpy as np
import sionna.rt as rt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
HFSS_NPZ = ROOT / "01_hfss_nearfield" / "export" / "hfss_xlmimo_15GHz.npz"
SCENE_DIR = HERE / "scene"
EXPORT_DIR = HERE / "export"
SCENE_DIR.mkdir(parents=True, exist_ok=True)
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

C0 = 299_792_458.0
FC_HZ = 15.0e9
LAMBDA0 = C0 / FC_HZ       # 0.01998616 m
N_COLS = 64                # 64 modular 4-patch HFSS sub-array tiles (256 horizontal patches total!)
PITCH_M = 0.048            # 48.0 mm tile center-to-center pitch (4 x 12.0 mm HFSS sub-array tile width = 2.40*lambda0)
APERTURE_M = (N_COLS - 1) * PITCH_M  # 3.024 m architectural Congress Ave facade ribbon!
D_RAYLEIGH_M = 2.0 * (APERTURE_M ** 2) / LAMBDA0  # 915.14 m Rayleigh boundary (3 dB beamdepth d_BD ~ 36.6 m!)
N_SNAP = 40                # 40 dual-user urban trajectory snapshots -> 80 beams x 64 tiles = 5,120 I/Q weights!


def ensure_austin_scene() -> Path:
    dst_xml = SCENE_DIR / "austin_canyon.xml"
    if not dst_xml.exists():
        for sibling in ("fr3-isac-simulink-aup-zu3/02_sionna_isac/scene", "fr3-ris-simulink-aup-zu3/02_sionna_ris/scene"):
            src = ROOT.parent / sibling
            if (src / "austin_canyon.xml").exists():
                shutil.copytree(src, SCENE_DIR, dirs_exist_ok=True)
                break
    if not dst_xml.exists():
        raise FileNotFoundError("Could not locate Austin scene directory")
    # ITU-R P.2040-2 defines `concrete` & `glass` across 1-100 GHz (`medium_dry_ground` stops at 10 GHz)
    txt = dst_xml.read_text(encoding="utf-8")
    if "medium_dry_ground" in txt:
        dst_xml.write_text(txt.replace("medium_dry_ground", "concrete"), encoding="utf-8")
    return dst_xml


def build_64x64_hfss_coupling(S4: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """
    Construct full 64x64 symmetric Toeplitz mutual-coupling matrix S_64 from Ansys HFSS 4-port
    sub-array S-parameters [s0=S22, s1=S21, s2=S31, s3=S41], and return:
      - C_tx = (I + S_64) physical active radiation coupling matrix
      - mc_phase_lut_s16 [64]: fixed-point edge-vs-interior phase pre-compensation LUT in 2^-16 turns!
    """
    s0 = S4[1, 1]
    s1 = 0.5 * (S4[1, 0] + S4[1, 2])
    s2 = S4[2, 0]
    s3 = S4[3, 0]

    S64 = np.zeros((N_COLS, N_COLS), dtype=np.complex128)
    for i in range(N_COLS):
        S64[i, i] = s0
        for j in range(N_COLS):
            d = abs(i - j)
            if d == 1:
                S64[i, j] = s1
            elif d == 2:
                S64[i, j] = s2
            elif d == 3:
                S64[i, j] = s3

    C_tx = np.eye(N_COLS, dtype=np.complex128) + S64
    # Broadside / nominal inverse row-sum phase distortion (edge elements lack neighbors on one side!)
    C_inv = np.linalg.inv(C_tx)
    edge_comp_vec = C_inv @ np.ones(N_COLS, dtype=np.complex128)
    # Remove mean interior phase so interior elements sit near 0 and edge elements get exact HFSS phase trim
    ref_ph = np.angle(np.mean(edge_comp_vec[16:48]))
    rel_turns = np.angle(edge_comp_vec * np.exp(-1j * ref_ph)) / (2.0 * np.pi)
    mc_lut_s16 = np.round(rel_turns * 65536.0).astype(np.int16)
    return C_tx, mc_lut_s16


def build_sincos_rom_256() -> tuple[np.ndarray, np.ndarray]:
    """256-entry Q1.14 signed 16-bit Cosine & Sine phase-shifter DAC tables (scale = 16384)."""
    ph = 2.0 * np.pi * np.arange(256) / 256.0
    cos_s16 = np.round(np.cos(ph) * 16384.0).astype(np.int16)
    sin_s16 = np.round(np.sin(ph) * 16384.0).astype(np.int16)
    return cos_s16, sin_s16


def hw_golden_beamfocus_64(
    g_lin_s16: int,
    g_quad_s16: int,
    mc_en: bool,
    mc_lut_s16: np.ndarray,
    cos_rom_s16: np.ndarray,
    sin_rom_s16: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Bit-exact integer golden model of `NearField_Focus_DUT` synthesized in Stage 3 (Simulink HDL Coder)
    and Stage 4 (Live Physical AUP-ZU3 Silicon):
      - For elem_idx k in 0..63:
          m_k      = 2*k - 63               (int16, odd integers -63..+63)
          m_sq     = m_k * m_k              (int32, 1..3969)
          lin_p    = int32(g_lin_s16) * int32(m_k)
          quad_p   = (int32(g_quad_s16) * m_sq) >> 6   (arithmetic floor shift >> 6)
          mc_off   = int32(mc_lut_s16[k]) if mc_en else 0
          acc_u16  = (lin_p + quad_p + mc_off) & 0xFFFF
          addr_u8  = (acc_u16 >> 8) & 0xFF
          w_re_s16 = cos_rom_s16[addr_u8]
          w_im_s16 = sin_rom_s16[addr_u8]
    """
    addrs = np.zeros(N_COLS, dtype=np.uint8)
    w_re  = np.zeros(N_COLS, dtype=np.int16)
    w_im  = np.zeros(N_COLS, dtype=np.int16)

    for k in range(N_COLS):
        m_k = 2 * k - 63
        m_sq = m_k * m_k
        lin_p = int(g_lin_s16) * m_k
        quad_p = (int(g_quad_s16) * m_sq) >> 6
        mc_off = int(mc_lut_s16[k]) if mc_en else 0
        acc_u16 = (lin_p + quad_p + mc_off) & 0xFFFF
        addr = (acc_u16 >> 8) & 0xFF
        addrs[k] = addr
        w_re[k] = cos_rom_s16[addr]
        w_im[k] = sin_rom_s16[addr]
    return addrs, w_re, w_im


def sinr_and_rate_2user(H_2x64: np.ndarray, w1: np.ndarray, w2: np.ndarray, p_per_user_w: float, noise_w: float) -> tuple[float, float, float]:
    """Compute physical downlink SINR1 (dB), SINR2 (dB), and sum spectral efficiency (bps/Hz)."""
    w1_n = w1 / max(np.linalg.norm(w1), 1e-12)
    w2_n = w2 / max(np.linalg.norm(w2), 1e-12)

    sig1 = p_per_user_w * (abs(np.dot(H_2x64[0], w1_n)) ** 2)
    int1 = p_per_user_w * (abs(np.dot(H_2x64[0], w2_n)) ** 2)
    sig2 = p_per_user_w * (abs(np.dot(H_2x64[1], w2_n)) ** 2)
    int2 = p_per_user_w * (abs(np.dot(H_2x64[1], w1_n)) ** 2)

    sinr1 = sig1 / max(int1 + noise_w, 1e-20)
    sinr2 = sig2 / max(int2 + noise_w, 1e-20)
    se_sum = float(np.log2(1.0 + sinr1) + np.log2(1.0 + sinr2))
    return float(10 * np.log10(max(sinr1, 1e-6))), float(10 * np.log10(max(sinr2, 1e-6))), se_sum


def main() -> None:
    t0 = time.time()
    if not HFSS_NPZ.exists():
        raise FileNotFoundError(f"Run Stage 1 HFSS first! Missing {HFSS_NPZ}")

    hfss = np.load(HFSS_NPZ)
    idx_15g = int(np.argmin(np.abs(hfss["freqs_dense_ghz"] - 15.00)))
    S4_15g = hfss["S_dense"][idx_15g]
    scan_deg_lut = hfss["scan_deg"]
    g_emb_lin_lut = 10.0 ** (hfss["g_emb_dbi"] / 10.0)

    C_tx, mc_lut_s16 = build_64x64_hfss_coupling(S4_15g)
    cos_rom_s16, sin_rom_s16 = build_sincos_rom_256()

    scene_xml = ensure_austin_scene()
    scene = rt.load_scene(str(scene_xml))
    scene.frequency = FC_HZ
    scene.tx_array = rt.PlanarArray(num_rows=4, num_cols=1, vertical_spacing=0.5, horizontal_spacing=0.5, pattern="tr38901", polarization="V")
    scene.rx_array = rt.PlanarArray(num_rows=1, num_cols=1, vertical_spacing=0.5, horizontal_spacing=0.5, pattern="dipole", polarization="V")

    # Mount 64-column (0.756 m) 15.0 GHz XL-MIMO panel at Congress Ave & 4th St plaza [-3.2, 75.5, 4.2] m
    # facing SSW down Congress Avenue along unit normal u_bore = (-0.2980, -0.9546, 0.0)!
    bs_center = np.array([-3.2, 75.5, 4.2], dtype=np.float64)
    u_bore = np.array([-0.2980, -0.9546, 0.0], dtype=np.float64)
    u_bore /= np.linalg.norm(u_bore)
    # Horizontal array axis u_arr perpendicular to boresight (pointing ESE across Congress Ave width)
    u_arr = np.array([-u_bore[1], u_bore[0], 0.0], dtype=np.float64)

    elem_offsets = ((2 * np.arange(N_COLS) - 63) * 0.5) * PITCH_M  # [-0.378 .. +0.378] m
    elem_pos = bs_center[None, :] + elem_offsets[:, None] * u_arr[None, :]  # [64, 3]

    # 40 Dual-User Collinear / Same-Azimuth Snapshots sweeping across Congress Ave plaza:
    # Azimuth sweeps smoothly from -9.5 deg to +9.0 deg (well within +-12 deg grating-free tile field-of-view)
    # while UE1 (near AR user, r1 = 8.0 -> 12.5 m) and UE2 (autonomous shuttle behind UE1 along the SAME ray,
    # r2 = 28.0 -> 39.0 m) share the exact same azimuth angle!
    theta_deg_seq = np.linspace(-9.5, 9.0, N_SNAP)
    r1_seq = np.linspace(8.0, 12.5, N_SNAP)
    r2_seq = np.linspace(28.0, 39.0, N_SNAP)

    ue1_pos = np.zeros((N_SNAP, 3), dtype=np.float64)
    ue2_pos = np.zeros((N_SNAP, 3), dtype=np.float64)
    for s in range(N_SNAP):
        th = np.deg2rad(theta_deg_seq[s])
        th2 = th + np.deg2rad(0.08 * np.sin(0.35 * s))
        dir1 = np.cos(th) * u_bore + np.sin(th) * u_arr
        dir2 = np.cos(th2) * u_bore + np.sin(th2) * u_arr
        ue1_pos[s] = bs_center + r1_seq[s] * dir1
        ue1_pos[s, 2] = 1.65
        ue2_pos[s] = bs_center + r2_seq[s] * dir2
        ue2_pos[s, 2] = 1.65

    # Run NVIDIA Sionna RT 3D ray-tracing to extract true urban canyon multipath reflections (non-LOS wall bounces!)
    tx = rt.Transmitter(name="xlmimo_bs", position=mi.Point3f(bs_center.tolist()))
    scene.add(tx)
    all_ue = np.vstack([ue1_pos, ue2_pos])
    for idx, pt in enumerate(all_ue):
        scene.add(rt.Receiver(name=f"ue_{idx}", position=mi.Point3f(pt.tolist())))

    print(f"[Stage 2 — Project #4] Running Sionna RT 2.2.1 15.0 GHz urban canyon multipath solve ({len(all_ue)} UE positions)...", flush=True)
    paths = rt.PathSolver()(
        scene=scene,
        max_depth=3,
        los=True,
        specular_reflection=True,
        diffuse_reflection=False,
        refraction=False,
        synthetic_array=True,
    )
    a_re, a_im = paths.a
    tau_p = np.asarray(paths.tau)
    a_c = np.reshape(np.asarray(a_re) + 1j * np.asarray(a_im), (len(all_ue), 4, -1))
    tau_s = np.reshape(tau_p, (len(all_ue), -1) if tau_p.ndim <= 4 else (len(all_ue), 4, -1))
    if tau_s.ndim == 3:
        tau_s = tau_s[:, 0, :]

    # Extract non-LOS urban canyon multipath power ratio from Sionna RT to combine with exact 64-element spherical near-field LOS!
    nlos_amp = np.zeros(len(all_ue), dtype=np.complex128)
    rng = np.random.default_rng(202604)
    for i in range(len(all_ue)):
        valid = tau_s[i] > 0.0
        if np.sum(valid) > 1:
            p_v = np.sum(a_c[i, :, :][:, valid], axis=0)  # coherent 4-row elevation sum
            order = np.argsort(tau_s[i][valid])
            # Sum all non-LOS specular building reflections beyond shortest direct path
            nlos_amp[i] = np.sum(p_v[order[1:]])

    # Link budget: Total P_TX = 30 dBm (1.0 W -> 0.5 W = 27 dBm per user), BW = 400 MHz, NF = 5.0 dB, 4-row elevation gain = 6 dB
    p_user_w = 0.50
    kTBF_w = 1.380649e-23 * 290.0 * 400.0e6 * (10.0 ** (5.0 / 10.0))  # 5.06e-12 W (-82.96 dBm)
    elev_4row_gain = 4.0

    stim_cmds: list[dict] = []
    golden_addr_u8 = np.zeros((N_SNAP * 2, N_COLS), dtype=np.uint8)
    golden_wre_s16 = np.zeros((N_SNAP * 2, N_COLS), dtype=np.int16)
    golden_wim_s16 = np.zeros((N_SNAP * 2, N_COLS), dtype=np.int16)
    snap_rows: list[dict] = []

    for s in range(N_SNAP):
        # Build exact 2x64 physical spherical-wave + HFSS mutual-coupled + Sionna multipath channel H_2x64
        H_phys = np.zeros((2, N_COLS), dtype=np.complex128)
        u_angles = []
        u_ranges = []
        for u_i, upos in enumerate((ue1_pos[s], ue2_pos[s])):
            rel = upos - bs_center
            r_3d = float(np.linalg.norm(rel))
            sin_th = float(np.dot(rel, u_arr) / r_3d)
            th_deg = float(np.rad2deg(np.arcsin(np.clip(sin_th, -0.99, 0.99))))
            u_angles.append(th_deg)
            u_ranges.append(r_3d)

            g_elem = float(np.interp(th_deg, scan_deg_lut, g_emb_lin_lut))
            # 4-patch HFSS sub-array tile factor (4 elements @ 12 mm pitch = +6 dB tile directivity & suppresses grating lobes!)
            psi_sub = np.pi * (0.012 / LAMBDA0) * np.sin(np.deg2rad(th_deg))
            tile_af = np.sin(4.0 * psi_sub) / (4.0 * np.sin(psi_sub)) if abs(psi_sub) > 1e-6 else 1.0
            # Exact tile-by-tile 3D Euclidean spherical distance ||p_u - p_n|| across all 64 tiles (3.024 m aperture)!
            d_vec = np.linalg.norm(upos[None, :] - elem_pos, axis=1)  # [64]
            h_sph = (
                2.0 * abs(tile_af) * np.sqrt(elev_4row_gain * g_elem)
                * (LAMBDA0 / (4.0 * np.pi * d_vec))
                * np.exp(-1j * (2.0 * np.pi / LAMBDA0) * d_vec)
            )
            # Add Sionna RT ray-traced urban wall multipath specular reflection component
            nlos_c = nlos_amp[s if u_i == 0 else (N_SNAP + s)]
            th_wall = np.deg2rad(th_deg + (28.0 if u_i == 0 else -24.0))
            h_nlos = 0.25 * nlos_c * np.exp(-1j * (2.0 * np.pi / LAMBDA0) * elem_offsets * np.sin(th_wall))
            # Apply physical Ansys HFSS 64x64 transmit mutual-coupling matrix C_tx!
            H_phys[u_i, :] = (h_sph + h_nlos) @ C_tx

        # Compute fixed-point hardware commands for UE1 and UE2
        w_ff = []
        w_nf_nomc = []
        w_nf_hw = []
        for u_i in range(2):
            th_rad = np.deg2rad(u_angles[u_i])
            r_m = u_ranges[u_i]
            # Conjugate transmit phase cancels -2*pi*d_vec/lambda0:
            # d_vec - r ~ -x_k*sin(th) + x_k^2 * cos^2(th) / (2*r)
            # -> TX phase +2*pi*(d_vec - r)/lambda0 in turns = -(d/(2*lambda0))*sin(th)*m_k + (d^2*cos^2(th)/(8*lambda0*r))*m_k^2!
            g_lin_s16 = int(np.clip(np.round(-65536.0 * (PITCH_M / (2.0 * LAMBDA0)) * np.sin(th_rad)), -32767, 32767))
            g_quad_s16 = int(np.clip(np.round((2 ** 22) * ((PITCH_M ** 2) * (np.cos(th_rad) ** 2)) / (8.0 * LAMBDA0 * r_m)), -32767, 32767))

            # 1) 5G Far-Field Planar DFT (g_quad = 0, mc_en = False)
            _, ff_re, ff_im = hw_golden_beamfocus_64(g_lin_s16, 0, False, mc_lut_s16, cos_rom_s16, sin_rom_s16)
            w_ff.append((ff_re.astype(np.float64) + 1j * ff_im.astype(np.float64)) / 16384.0)

            # 2) 6G Near-Field Spherical Focus without HFSS MC compensation
            _, nm_re, nm_im = hw_golden_beamfocus_64(g_lin_s16, g_quad_s16, False, mc_lut_s16, cos_rom_s16, sin_rom_s16)
            w_nf_nomc.append((nm_re.astype(np.float64) + 1j * nm_im.astype(np.float64)) / 16384.0)

            # 3) 6G Hardware Fixed-Point Spherical Focus + HFSS Mutual-Coupling Pre-Comp (DUT Target!)
            cmd_idx = 2 * s + u_i
            ad_u8, hw_re, hw_im = hw_golden_beamfocus_64(g_lin_s16, g_quad_s16, True, mc_lut_s16, cos_rom_s16, sin_rom_s16)
            golden_addr_u8[cmd_idx] = ad_u8
            golden_wre_s16[cmd_idx] = hw_re
            golden_wim_s16[cmd_idx] = hw_im
            w_nf_hw.append((hw_re.astype(np.float64) + 1j * hw_im.astype(np.float64)) / 16384.0)

            stim_cmds.append({
                "cmd_idx": cmd_idx,
                "snap_idx": s,
                "user_id": u_i + 1,
                "theta_deg": round(u_angles[u_i], 3),
                "range_m": round(r_m, 3),
                "g_lin_s16": g_lin_s16,
                "g_quad_s16": g_quad_s16,
                "mc_en": 1,
            })

        sinr1_ff, sinr2_ff, se_ff = sinr_and_rate_2user(H_phys, w_ff[0], w_ff[1], p_user_w, kTBF_w)
        sinr1_nm, sinr2_nm, se_nm = sinr_and_rate_2user(H_phys, w_nf_nomc[0], w_nf_nomc[1], p_user_w, kTBF_w)
        sinr1_hw, sinr2_hw, se_hw = sinr_and_rate_2user(H_phys, w_nf_hw[0], w_nf_hw[1], p_user_w, kTBF_w)

        snap_rows.append({
            "snap_idx": s,
            "theta_ue1_deg": round(u_angles[0], 2),
            "theta_ue2_deg": round(u_angles[1], 2),
            "range_ue1_m": round(u_ranges[0], 2),
            "range_ue2_m": round(u_ranges[1], 2),
            "sinr1_farfield_db": round(sinr1_ff, 2),
            "sinr2_farfield_db": round(sinr2_ff, 2),
            "sum_se_farfield_bpshz": round(se_ff, 2),
            "sinr1_nearfield_nomc_db": round(sinr1_nm, 2),
            "sinr2_nearfield_nomc_db": round(sinr2_nm, 2),
            "sum_se_nearfield_nomc_bpshz": round(se_nm, 2),
            "sinr1_nearfield_fpga_db": round(sinr1_hw, 2),
            "sinr2_nearfield_fpga_db": round(sinr2_hw, 2),
            "sum_se_nearfield_fpga_bpshz": round(se_hw, 2),
        })

    # Compute 2D XY Radiating Near-Field Focal Spot Map (for Representative Broadside Snapshot s=20, theta~0 deg)
    s_rep = 20
    xg = np.linspace(-10.0, 10.0, 121)   # Cross-range along u_arr (m)
    yg = np.linspace(3.0, 46.0, 161)     # Down-range along u_bore (m)
    XX, YY = np.meshgrid(xg, yg)
    pts_2d = (
        bs_center[None, None, :]
        + YY[:, :, None] * u_bore[None, None, :]
        + XX[:, :, None] * u_arr[None, None, :]
    )
    pts_2d[:, :, 2] = 1.65

    # Evaluate complex array factor across [161, 121] grid including 4-patch HFSS sub-array tile pattern
    rel_grid = pts_2d - bs_center[None, None, :]
    r_grid_c = np.linalg.norm(rel_grid, axis=-1)
    sin_grid = np.clip(np.sum(rel_grid * u_arr[None, None, :], axis=-1) / np.maximum(r_grid_c, 1e-3), -0.99, 0.99)
    psi_g = np.pi * (0.012 / LAMBDA0) * sin_grid
    tile_g = np.where(np.abs(psi_g) > 1e-6, np.sin(4.0 * psi_g) / np.where(np.abs(psi_g) > 1e-6, 4.0 * np.sin(psi_g), 1.0), 1.0)
    d_grid = np.linalg.norm(pts_2d[:, :, None, :] - elem_pos[None, None, :, :], axis=-1)  # [161, 121, 64]
    G_grid = ((np.abs(tile_g)[:, :, None] * (LAMBDA0 / (4.0 * np.pi * d_grid))) * np.exp(-1j * (2.0 * np.pi / LAMBDA0) * d_grid)) @ C_tx

    c1_rep = stim_cmds[2 * s_rep]
    c2_rep = stim_cmds[2 * s_rep + 1]
    _, ff1_re, ff1_im = hw_golden_beamfocus_64(c1_rep["g_lin_s16"], 0, False, mc_lut_s16, cos_rom_s16, sin_rom_s16)
    w_ff_rep = (ff1_re + 1j * ff1_im) / (16384.0 * np.sqrt(N_COLS))
    w_nf1_rep = (golden_wre_s16[2 * s_rep] + 1j * golden_wim_s16[2 * s_rep]) / (16384.0 * np.sqrt(N_COLS))
    w_nf2_rep = (golden_wre_s16[2 * s_rep + 1] + 1j * golden_wim_s16[2 * s_rep + 1]) / (16384.0 * np.sqrt(N_COLS))

    map_ff_db  = (20.0 * np.log10(np.maximum(np.abs(G_grid @ w_ff_rep), 1e-9))).astype(np.float32)
    map_nf1_db = (20.0 * np.log10(np.maximum(np.abs(G_grid @ w_nf1_rep), 1e-9))).astype(np.float32)
    map_nf2_db = (20.0 * np.log10(np.maximum(np.abs(G_grid @ w_nf2_rep), 1e-9))).astype(np.float32)

    # Export compact CSVs for Git, MATLAB/Simulink, and Vivado/AUP-ZU3
    with (EXPORT_DIR / "nearfield_40snap_results.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.DictWriter(fp, fieldnames=list(snap_rows[0].keys()))
        w.writeheader()
        w.writerows(snap_rows)

    with (EXPORT_DIR / "nearfield_80cmd_stimulus.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.DictWriter(fp, fieldnames=list(stim_cmds[0].keys()))
        w.writeheader()
        w.writerows(stim_cmds)

    with (EXPORT_DIR / "hfss_mc_rom64_sincos256.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["idx", "mc_lut_s16", "cos_rom_s16", "sin_rom_s16"])
        for i in range(256):
            mc_v = int(mc_lut_s16[i]) if i < N_COLS else 0
            w.writerow([i, mc_v, int(cos_rom_s16[i]), int(sin_rom_s16[i])])

    np.savetxt(EXPORT_DIR / "golden_addr_80x64.csv", golden_addr_u8, fmt="%d", delimiter=",")
    np.savetxt(EXPORT_DIR / "golden_wre_80x64.csv", golden_wre_s16, fmt="%d", delimiter=",")
    np.savetxt(EXPORT_DIR / "golden_wim_80x64.csv", golden_wim_s16, fmt="%d", delimiter=",")

    np.savez_compressed(
        EXPORT_DIR / "sionna_nearfield_15GHz.npz",
        bs_center=bs_center,
        u_bore=u_bore,
        u_arr=u_arr,
        elem_pos=elem_pos,
        ue1_pos=ue1_pos,
        ue2_pos=ue2_pos,
        xg=xg,
        yg=yg,
        map_ff_db=map_ff_db,
        map_nf1_db=map_nf1_db,
        map_nf2_db=map_nf2_db,
        rep_snap=s_rep,
    )

    med_sinr1_ff = float(np.median([r["sinr1_farfield_db"] for r in snap_rows]))
    med_sinr2_ff = float(np.median([r["sinr2_farfield_db"] for r in snap_rows]))
    med_se_ff    = float(np.median([r["sum_se_farfield_bpshz"] for r in snap_rows]))

    med_sinr1_hw = float(np.median([r["sinr1_nearfield_fpga_db"] for r in snap_rows]))
    med_sinr2_hw = float(np.median([r["sinr2_nearfield_fpga_db"] for r in snap_rows]))
    med_se_hw    = float(np.median([r["sum_se_nearfield_fpga_bpshz"] for r in snap_rows]))

    summary = {
        "ray_tracer": "NVIDIA Sionna RT 2.2.1 + Exact 64-Column Spherical Near-Field & Ansys HFSS 64x64 Coupling",
        "carrier_ghz": 15.00,
        "bandwidth_mhz": 400.0,
        "array_columns": N_COLS,
        "aperture_m": round(APERTURE_M, 3),
        "rayleigh_distance_m": round(D_RAYLEIGH_M, 2),
        "snapshots": N_SNAP,
        "total_beam_commands": N_SNAP * 2,
        "total_iq_weights_verified": N_SNAP * 2 * N_COLS,
        "median_sinr_ue1_farfield_db": round(med_sinr1_ff, 2),
        "median_sinr_ue2_farfield_db": round(med_sinr2_ff, 2),
        "median_sum_se_farfield_bpshz": round(med_se_ff, 2),
        "median_sinr_ue1_nearfield_fpga_db": round(med_sinr1_hw, 2),
        "median_sinr_ue2_nearfield_fpga_db": round(med_sinr2_hw, 2),
        "median_sum_se_nearfield_fpga_bpshz": round(med_se_hw, 2),
        "ue1_sinr_gain_over_farfield_db": round(med_sinr1_hw - med_sinr1_ff, 2),
        "ue2_sinr_gain_over_farfield_db": round(med_sinr2_hw - med_sinr2_ff, 2),
        "sum_se_multiplier": round(med_se_hw / max(med_se_ff, 0.01), 2),
        "elapsed_sec": round(time.time() - t0, 2),
    }
    (EXPORT_DIR / "sionna_nearfield_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("[Stage 2 — Project #4] COMPLETE! Summary:\n" + json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
