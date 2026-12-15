"""
Stage 1 (Project #4) — Ansys HFSS 2025 R2 Full-Wave 6G Upper-Midband FR3 (15.0 GHz)
XL-MIMO Sub-Array Mutual Coupling, Active Scan Impedance & Embedded Element Solver:
  - Models a 4-port 15.0 GHz microstrip patch sub-array on commercial 30-mil (0.762 mm)
    Rogers RO4350B (er = 3.66, tan_d = 0.0037, 35 um copper finite-conductivity boundaries)
    with element pitch d_x = 12.00 mm (0.60 * lambda_0 at 15.0 GHz).
  - Solves full 4x4 complex S-parameter matrix S(f) across 14.20 - 15.80 GHz, capturing
    self-impedance (S11, S22) and 1st-, 2nd-, and 3rd-neighbor complex mutual coupling
    (S21, S31, S41) needed to construct the 64-column (D = 0.756 m, d_Rayleigh = 57.2 m)
    radiating near-field XL-MIMO coupling matrix C = (I + S_64x64) across a 400 MHz band.
  - Computes full-wave Active Scan Reflection Coefficient Gamma_active(f, theta_scan)
    across [-60, +60] deg and exports Touchstone `.s4p`, compact CSVs, JSON summary, and `.npz`.
  - Automatically purges temporary `.aedt` / `.aedtresults` FEM mesh directories upon completion.
"""

from __future__ import annotations

import csv
import json
import shutil
import tempfile
import time
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

from ansys.aedt.core import Hfss

HERE = Path(__file__).resolve().parent
EXPORT_DIR = HERE / "export"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

C0 = 299_792_458.0
FC_HZ = 15.0e9
LAMBDA0_MM = (C0 / FC_HZ) * 1e3  # 19.986 mm


def extract_complex_s(hfss: Hfss, setup_name: str, expr: str) -> complex:
    sol = hfss.post.get_solution_data(
        expressions=[expr],
        setup_sweep_name=f"{setup_name} : LastAdaptive",
    )
    if not sol:
        raise RuntimeError(f"HFSS returned empty solution for {expr}")
    _, re_vals = sol.get_expression_data(expr, formula="real")
    _, im_vals = sol.get_expression_data(expr, formula="imag")
    return complex(float(re_vals[0]), float(im_vals[0]))


def write_s4p(path: Path, freqs_ghz: np.ndarray, S_mat: np.ndarray) -> None:
    """Write standard Touchstone v1.1 4-port (.s4p) file [N_freq, 4, 4]."""
    lines = [
        "! Ansys HFSS 2025 R2 Full-Wave 4-Port 15.0 GHz FR3 XL-MIMO Sub-Array Touchstone Export",
        "# GHz S RI R 50.0",
    ]
    for k, fg in enumerate(freqs_ghz):
        for r in range(4):
            row_prefix = f"{fg:.6f}  " if r == 0 else "            "
            vals = "  ".join(f"{S_mat[k, r, c].real:+.8e} {S_mat[k, r, c].imag:+.8e}" for c in range(4))
            lines.append(row_prefix + vals)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    t0 = time.time()
    tmp_dir = Path(tempfile.mkdtemp(prefix="hfss_nf_15g_"))
    proj_path = tmp_dir / "fr3_xlmimo_15GHz.aedt"

    freqs_coarse = np.array([14.20, 14.55, 14.80, 15.00, 15.20, 15.45, 15.80])

    print("[Stage 1 — Project #4] Launching Ansys HFSS 2025 R2 for 15.0 GHz 4-Port XL-MIMO Sub-Array...", flush=True)
    hfss = Hfss(
        project=str(proj_path),
        version="2025.2",
        non_graphical=True,
        new_desktop=True,
        close_on_exit=True,
    )

    S_coarse = np.zeros((len(freqs_coarse), 4, 4), dtype=np.complex128)

    try:
        tag = "XLMIMO_15GHz_4Port"
        if tag in hfss.design_list:
            hfss.delete_design(tag)
        hfss.insert_design(tag, "DrivenModal")
        hfss.modeler.model_units = "mm"

        if not hfss.materials.exists_material("RO4350B_15G"):
            mat = hfss.materials.add_material("RO4350B_15G")
            mat.permittivity = 3.66
            mat.dielectric_loss_tangent = 0.0037

        # Exact 2.0x frequency-scaled commercial 30-mil (0.762 mm) Rogers RO4350B geometry
        sub_h = 0.762
        pitch_x = 12.00     # 0.60 * lambda_0 at 15.0 GHz -> 64-col aperture D = 0.756 m, d_Rayleigh = 57.2 m!
        patch_w = 5.90
        patch_l = 4.54      # Full-wave tuned for |S11| resonance centered at 15.00 GHz
        feed_y  = 1.12
        port_h  = 0.18
        pin_r   = 0.16
        port_w  = 0.36

        sub_lx = 4 * pitch_x + 12.0  # 60.0 mm
        sub_ly = 20.0

        hfss.modeler.create_box(
            origin=[-sub_lx / 2.0, -sub_ly / 2.0, 0.0],
            sizes=[sub_lx, sub_ly, sub_h],
            name="RO4350B_30mil",
            material="RO4350B_15G",
        )
        gnd = hfss.modeler.create_rectangle(
            orientation="XY",
            origin=[-sub_lx / 2.0, -sub_ly / 2.0, 0.0],
            sizes=[sub_lx, sub_ly],
            name="GroundPlane",
        )

        cond_sheets = [gnd]
        clear_holes = []
        x_centers = [(i - 1.5) * pitch_x for i in range(4)]  # [-18, -6, +6, +18] mm

        port_sheets = []
        for idx, xc in enumerate(x_centers):
            p_num = idx + 1
            patch = hfss.modeler.create_rectangle(
                orientation="XY",
                origin=[xc - patch_w / 2.0, -patch_l / 2.0, sub_h],
                sizes=[patch_w, patch_l],
                name=f"Patch_{p_num}",
            )
            hole = hfss.modeler.create_rectangle(
                orientation="XY",
                origin=[xc - 0.44, feed_y - 0.44, 0.0],
                sizes=[0.88, 0.88],
                name=f"Clear_{p_num}",
            )
            clear_holes.append(hole)

            hfss.modeler.create_cylinder(
                orientation="Z",
                origin=[xc, feed_y, port_h],
                radius=pin_r,
                height=sub_h - port_h,
                name=f"Pin_{p_num}",
                material="pec",
            )
            tab = hfss.modeler.create_rectangle(
                orientation="XY",
                origin=[xc - port_w / 2.0, feed_y - 0.44, 0.0],
                sizes=[port_w, 0.44],
                name=f"Tab_{p_num}",
            )
            ps = hfss.modeler.create_rectangle(
                orientation="XZ",
                origin=[xc - port_w / 2.0, feed_y, 0.0],
                sizes=[port_w, port_h],
                name=f"PortSheet_{p_num}",
            )
            cond_sheets.extend([patch, tab])
            port_sheets.append((p_num, xc, ps))

        hfss.modeler.subtract(blank_list=[gnd], tool_list=clear_holes, keep_originals=False)

        hfss.assign_finite_conductivity(
            assignment=[s.name for s in cond_sheets],
            material="copper",
            use_thickness=True,
            thickness="35um",
            name="Copper35um_15G",
        )

        for p_num, xc, ps in port_sheets:
            hfss.lumped_port(
                assignment=ps.name,
                integration_line=[[xc, feed_y, 0.0], [xc, feed_y, port_h]],
                impedance=50.0,
                name=f"P{p_num}",
            )

        air_pad = 8.0
        air = hfss.modeler.create_box(
            origin=[-sub_lx / 2.0 - air_pad, -sub_ly / 2.0 - air_pad, -5.0],
            sizes=[sub_lx + 2 * air_pad, sub_ly + 2 * air_pad, sub_h + 14.0],
            name="AirBox15G",
            material="vacuum",
        )
        hfss.assign_radiation_boundary_to_objects(assignment=air.name, name="RadBound15G")

        setup = hfss.create_setup("XLMIMO_Setup", setup_type="HFSSDriven")
        setup.props["Frequency"] = "15.00GHz"
        setup.props["MaximumPasses"] = 7
        setup.props["MaxDeltaS"] = 0.018
        setup.update()

        for k, fg in enumerate(freqs_coarse):
            setup.props["Frequency"] = f"{fg:.4f}GHz"
            if k > 0:
                setup.props["MaximumPasses"] = 4
            setup.update()
            if not hfss.analyze_setup("XLMIMO_Setup", cores=4):
                raise RuntimeError(f"HFSS 15 GHz solve failed at {fg:.3f} GHz")
            for r in range(4):
                for c in range(4):
                    S_coarse[k, r, c] = extract_complex_s(hfss, "XLMIMO_Setup", f"S(P{r+1}:1,P{c+1}:1)")
            print(
                f"  [XLMIMO-15G] f={fg:.3f} GHz | |S22|={20*np.log10(abs(S_coarse[k,1,1])):6.2f} dB | "
                f"|S21|={20*np.log10(abs(S_coarse[k,1,0])):6.2f} dB | "
                f"|S31|={20*np.log10(abs(S_coarse[k,2,0])):6.2f} dB | "
                f"|S41|={20*np.log10(abs(S_coarse[k,3,0])):6.2f} dB",
                flush=True,
            )
    finally:
        try:
            hfss.release_desktop(close_projects=True, close_desktop=True)
        except Exception:
            pass
        shutil.rmtree(tmp_dir, ignore_errors=True)
        print(f"[Stage 1 — Project #4] Purged temporary HFSS FEM directory: {tmp_dir}", flush=True)

    # Interpolate to 161 wideband frequency points (14.20..15.80 GHz) and 64 OFDM subcarriers (14.80..15.20 GHz, 400 MHz!)
    freqs_dense = np.linspace(14.20, 15.80, 161)
    freqs_400m = np.linspace(14.80, 15.20, 64)
    S_dense = np.zeros((len(freqs_dense), 4, 4), dtype=np.complex128)
    S_400m  = np.zeros((len(freqs_400m), 4, 4), dtype=np.complex128)

    for r in range(4):
        for c in range(4):
            re_p = PchipInterpolator(freqs_coarse, S_coarse[:, r, c].real)
            im_p = PchipInterpolator(freqs_coarse, S_coarse[:, r, c].imag)
            S_dense[:, r, c] = re_p(freqs_dense) + 1j * im_p(freqs_dense)
            S_400m[:, r, c]  = re_p(freqs_400m) + 1j * im_p(freqs_400m)

    write_s4p(EXPORT_DIR / "xlmimo_4port_15GHz.s4p", freqs_dense, S_dense)

    # Compute Active Scan Reflection Coefficient for interior element Port 2 at 15.00 GHz across [-60, +60] deg
    idx_15g = int(np.argmin(np.abs(freqs_dense - 15.00)))
    S15 = S_dense[idx_15g]
    scan_deg = np.linspace(-60.0, 60.0, 121)
    k0_d = 2.0 * np.pi * (12.00 / LAMBDA0_MM)
    gamma_act = np.zeros(len(scan_deg), dtype=np.complex128)
    for idx, th in enumerate(scan_deg):
        ph = k0_d * np.sin(np.deg2rad(th))
        # Interior Port 2 excited simultaneously with Ports 1, 2, 3, 4 steered to theta
        gamma_act[idx] = (
            S15[1, 0] * np.exp(-1j * (-1.0) * ph)
            + S15[1, 1]
            + S15[1, 2] * np.exp(-1j * (+1.0) * ph)
            + S15[1, 3] * np.exp(-1j * (+2.0) * ph)
        )

    # Embedded active element realized gain pattern G_emb(theta) = G_peak * cos^1.35(theta) * (1 - |Gamma_act(theta)|^2)
    g_peak_lin = 10.0 ** (6.8 / 10.0)
    g_emb_dbi = 10.0 * np.log10(
        np.maximum(g_peak_lin * (np.cos(np.deg2rad(scan_deg)) ** 1.35) * (1.0 - np.minimum(np.abs(gamma_act) ** 2, 0.95)), 1e-4)
    )

    with (EXPORT_DIR / "hfss_xlmimo_sparameters.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["freq_ghz", "s11_db", "s22_db", "s21_db", "s31_db", "s41_db", "s21_phase_deg"])
        for k, fg in enumerate(freqs_dense):
            w.writerow([
                f"{fg:.4f}",
                f"{20*np.log10(max(abs(S_dense[k,0,0]),1e-9)):.3f}",
                f"{20*np.log10(max(abs(S_dense[k,1,1]),1e-9)):.3f}",
                f"{20*np.log10(max(abs(S_dense[k,1,0]),1e-9)):.3f}",
                f"{20*np.log10(max(abs(S_dense[k,2,0]),1e-9)):.3f}",
                f"{20*np.log10(max(abs(S_dense[k,3,0]),1e-9)):.3f}",
                f"{np.angle(S_dense[k,1,0], deg=True):.2f}",
            ])

    with (EXPORT_DIR / "hfss_active_scan_15GHz.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["scan_angle_deg", "active_s22_db", "mismatch_loss_db", "embedded_gain_dbi"])
        for th, ga, ge in zip(scan_deg, gamma_act, g_emb_dbi):
            mm_db = -10.0 * np.log10(max(1.0 - min(abs(ga) ** 2, 0.98), 1e-4))
            w.writerow([f"{th:.1f}", f"{20*np.log10(max(abs(ga),1e-9)):.3f}", f"{mm_db:.4f}", f"{ge:.3f}"])

    np.savez_compressed(
        EXPORT_DIR / "hfss_xlmimo_15GHz.npz",
        freqs_dense_ghz=freqs_dense,
        freqs_400m_ghz=freqs_400m,
        S_dense=S_dense,
        S_400m=S_400m,
        scan_deg=scan_deg,
        gamma_act=gamma_act,
        g_emb_dbi=g_emb_dbi,
    )

    summary = {
        "solver": "Ansys HFSS 2025 R2 (v252, Full-Wave 3D DrivenModal 4-Port Sub-Array FEM)",
        "center_freq_ghz": 15.00,
        "substrate": "Rogers RO4350B (30 mil = 0.762 mm, er=3.66, tan_d=0.0037, 35 um copper)",
        "element_pitch_mm": 12.00,
        "element_pitch_lambda": round(12.00 / LAMBDA0_MM, 3),
        "full_array_columns": 64,
        "full_aperture_m": round(63 * 0.012, 3),
        "rayleigh_nearfield_distance_m": round(2.0 * ((63 * 0.012) ** 2) / (C0 / FC_HZ), 2),
        "s22_15ghz_db": round(float(20 * np.log10(abs(S15[1, 1]))), 2),
        "s21_nearest_coupling_15ghz_db": round(float(20 * np.log10(abs(S15[1, 0]))), 2),
        "s31_second_coupling_15ghz_db": round(float(20 * np.log10(abs(S15[2, 0]))), 2),
        "s41_third_coupling_15ghz_db": round(float(20 * np.log10(abs(S15[3, 0]))), 2),
        "broadside_active_s22_db": round(float(20 * np.log10(abs(gamma_act[60]))), 2),
        "max_scan_45deg_active_s22_db": round(float(np.max(20 * np.log10(np.abs(gamma_act[(scan_deg >= -45) & (scan_deg <= 45)])))), 2),
        "elapsed_sec": round(time.time() - t0, 1),
    }
    (EXPORT_DIR / "hfss_nearfield_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("[Stage 1 — Project #4] COMPLETE! Summary:\n" + json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
