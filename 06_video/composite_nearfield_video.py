"""
Stage 6c (Project #4) — Composite Disciplined Scientific Telemetry & Live AUP-ZU3
Digital Accelerator HUD onto all 600 native 1920x1080 frames (25.0 s @ 24 fps),
explicitly distinguishing Simulated 256-Radiator Channel SINR/SE from Live AUP-ZU3
Silicon Digital Accelerator Latency & 69,120-Weight Verification.
"""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RENDERS = HERE / "renders"
THUMB_DIR = HERE / "focal_thumbs"
COMP_DIR = HERE / "composited"
DOCS_DIR = ROOT / "docs"
COMP_DIR.mkdir(parents=True, exist_ok=True)
DOCS_DIR.mkdir(parents=True, exist_ok=True)
ACT2_COLLIDE = 97
ACT3_FOCUS   = 205
ACT4_TRACK   = 361
ACT5_AERIAL  = 493


def find_ffmpeg() -> str:
    w = shutil.which("ffmpeg")
    if w:
        return w
    raise FileNotFoundError("ffmpeg executable not found on PATH")


def load_font(size: int, bold: bool = False):
    candidates = [
        r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf",
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
    ]
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size=size)
    return ImageFont.load_default()


def main() -> None:
    data = json.loads((HERE / "video_data.json").read_text(encoding="utf-8"))
    snaps = data["snaps"]
    ph1 = data["ph_ue1_deg"]
    ph2 = data["ph_ue2_deg"]
    hil = data["hil_summary"]
    sio = data["sio_summary"]
    hfss = data["hfss_summary"]

    f_title = load_font(24, bold=True)
    f_sub   = load_font(15, bold=False)
    f_mono  = load_font(14, bold=True)
    f_small = load_font(13, bold=False)

    n_frames = 600
    for f in range(1, n_frames + 1):
        base = Image.open(RENDERS / f"frame_{f:04d}.png").convert("RGBA")
        ov = Image.new("RGBA", base.size, (0, 0, 0, 0))
        drw = ImageDraw.Draw(ov)

        is_ff = f < ACT3_FOCUS
        if is_ff:
            sn_idx = min(max(int(round(8.0 + 4.0 * ((f - 1) / float(ACT3_FOCUS - 1)))), 0), 19)
        else:
            # Sweep across collinear + multi-regime snapshots smoothly
            sn_idx = min(max(int((f - ACT3_FOCUS) * 40 / (n_frames - ACT3_FOCUS + 1)), 0), 39)
        sr = snaps[sn_idx]

        # Top-Left 5-Act Engineering Banner (Scientifically Disciplined Attribution)
        drw.rounded_rectangle([28, 24, 1210, 108], radius=12, fill=(10, 18, 30, 212), outline=(45, 205, 225, 185), width=2)
        if f < ACT2_COLLIDE:
            t_txt = "6G FR3 (15.0 GHz) 256-Radiator (64-Tile) XL-MIMO + Live AUP-ZU3 Digital Engine"
            s_txt = f"8-Port Ansys HFSS Subarray Pair (12 mm Patch / 48 mm Tile Pitch, D=3.024 m, Passivity sigma={hfss['passivity_sigma_max_s256x256']:.3f})"
        elif f < ACT3_FOCUS:
            t_txt = "Simulated 5G Far-Field Planar DFT Collision Inside Near-Field (< 915.1 m)"
            s_txt = f"256-Radiator Sionna RT Twin: Collinear UE1 ({sr['range_ue1_m']} m) & UE2 ({sr['range_ue2_m']} m) Collide at {sr['theta_ue1_deg']} deg!"
        elif f < ACT4_TRACK:
            t_txt = "6G Fresnel Polar-Domain (theta, r) 3D Beamfocusing (Live AUP-ZU3 Weights)"
            s_txt = f"Simulated Finite-Depth Spot Isolates UE1 ({sr['range_ue1_m']} m) vs Exact Spherical (< {sio['max_fresnel_fpga_vs_exact_gain_loss_r_ge_8m_db']:.2f} dB Loss)"
        elif f < ACT5_AERIAL:
            t_txt = f"Multi-Regime 256-Radiator Ray-Traced Twin ({sr['scenario'].replace('_', ' ').upper()})"
            s_txt = f"PL Core: {hil['internal_pl_core_64col_latency_us']:.3f} us ({hil['internal_pl_core_cycles']} clk) · Measured E2E AXI+Readout: {hil['measured_e2e_axi_write_compute_64word_read_us']:.2f} us"
        else:
            t_txt = "Electromagnetics-to-Silicon Summary (Simulated Channel + Live XCZU3EG HIL)"
            s_txt = f"Sim. Collinear SE: {sio['simulated_collinear_sum_se_farfield_bpshz']:.2f}->{sio['simulated_collinear_sum_se_fresnel_fpga_bpshz']:.2f} bps/Hz (RZF {sio['simulated_collinear_sum_se_fullcsi_rzf_bpshz']:.2f}) · 0/{hil['total_complex_weights_verified_on_silicon']:,} Silicon Bit Err"

        drw.text((46, 36), t_txt, font=f_title, fill=(245, 250, 255, 255))
        drw.text((46, 72), s_txt, font=f_sub, fill=(165, 218, 238, 240))

        # Top-Right Live AUP-ZU3 Digital Accelerator + Simulated Channel HUD
        hx0, hy0, hx1, hy1 = 1412, 24, 1892, 406
        drw.rounded_rectangle([hx0, hy0, hx1, hy1], radius=12, fill=(9, 16, 28, 222), outline=(40, 225, 175, 185), width=2)
        drw.text((hx0 + 14, hy0 + 11), f"LIVE AUP-ZU3 HIL ({hil['zynqmp_csu_idcode']}) + SIM CH", font=f_mono, fill=(55, 245, 185, 255))

        thumb_nm = "map_ff.png" if is_ff else ("map_nf1.png" if (f // 24) % 2 == 0 else "map_nf2.png")
        mp_im = Image.open(THUMB_DIR / thumb_nm).convert("RGBA")
        ov.paste(mp_im, (hx0 + 14, hy0 + 40))
        drw.rectangle([hx0 + 14, hy0 + 40, hx0 + 210, hy0 + 192], outline=(110, 150, 185, 200), width=1)
        drw.text((hx0 + 16, hy0 + 196), "Sim 256-Rad XY Gain (3..46m)", font=f_small, fill=(175, 198, 220, 230))

        sinr1 = float(sr["sinr1_farfield_db"] if is_ff else sr["sinr1_nearfield_fpga_db"])
        sinr2 = float(sr["sinr2_farfield_db"] if is_ff else sr["sinr2_nearfield_fpga_db"])
        se_v  = float(sr["sum_se_farfield_bpshz"] if is_ff else sr["sum_se_nearfield_fpga_bpshz"])

        tx_x = hx0 + 220
        lines = [
            (f"WEIGHTS: {'5G FAR-FIELD' if is_ff else 'ZU3 FRESNEL'}", (255, 95, 105, 255) if is_ff else (65, 245, 175, 255)),
            (f"UE1/2 R: {float(sr['range_ue1_m']):4.1f}m / {float(sr['range_ue2_m']):4.1f}m", (235, 245, 255, 255)),
            (f"AZIM1/2: {float(sr['theta_ue1_deg']):+4.1f}/{float(sr['theta_ue2_deg']):+4.1f} deg", (195, 225, 245, 255)),
            (f"SIM SN1: {sinr1:+5.1f} dB (UE1)", (255, 105, 110, 255) if is_ff else (95, 250, 195, 255)),
            (f"SIM SN2: {sinr2:+5.1f} dB (UE2)", (255, 105, 110, 255) if is_ff else (255, 205, 85, 255)),
            (f"SIM SE : {se_v:5.2f} bps/Hz", (245, 250, 255, 255)),
            (f"PL CORE: {hil['internal_pl_core_64col_latency_us']:.3f} us ({hil['internal_pl_core_cycles']}c)", (165, 220, 250, 255)),
            (f"E2E AXI: {hil['measured_e2e_axi_write_compute_64word_read_us']:.2f} us (A53->PL)", (255, 215, 120, 255)),
        ]
        for li, (txt, col) in enumerate(lines):
            drw.text((tx_x, hy0 + 39 + li * 21), txt, font=f_mono, fill=col)

        # Silicon 64-Tile Fresnel Phase Curvature Sparkline Box
        sx0, sy0, sx1, sy1 = hx0 + 14, hy0 + 224, hx1 - 14, hy0 + 334
        drw.rectangle([sx0, sy0, sx1, sy1], fill=(14, 24, 40, 200), outline=(75, 115, 150, 160), width=1)
        drw.text((sx0 + 8, sy0 + 4), f"AUP-ZU3 64-Tile Fresnel Curvature (0/{hil['total_complex_weights_verified_on_silicon']:,} Err)", font=f_small, fill=(195, 220, 240, 240))

        def spherical_curv(p_vec: list[float]) -> list[float]:
            sl = (p_vec[-1] - p_vec[0]) / 63.0
            det = [p_vec[k] - (p_vec[0] + sl * k) for k in range(64)]
            c32 = det[32]
            return [v - c32 for v in det]

        c1_vec = spherical_curv(ph1[sn_idx])
        c2_vec = spherical_curv(ph2[sn_idx])
        ph_lo = min(min(c1_vec), min(c2_vec), -40.0)
        ph_hi = max(max(c1_vec), max(c2_vec), 400.0)
        ph_span = max(ph_hi - ph_lo, 200.0)

        def map_ph(col_i: int, deg_v: float) -> tuple[int, int]:
            px = int(round(sx0 + 10 + (col_i / 63.0) * (sx1 - sx0 - 20)))
            ty = float(max(min((deg_v - ph_lo) / ph_span, 1.0), 0.0))
            py = int(round(sy1 - 8 - ty * (sy1 - sy0 - 30)))
            return (px, py)

        if is_ff:
            pts1 = [map_ph(k, 0.0) for k in range(64)]
            drw.line(pts1, fill=(245, 85, 95, 230), width=2)
        else:
            pts1 = [map_ph(k, c1_vec[k]) for k in range(64)]
            pts2 = [map_ph(k, c2_vec[k]) for k in range(64)]
            drw.line(pts2, fill=(255, 200, 75, 235), width=2)
            drw.line(pts1, fill=(65, 245, 185, 245), width=3)

        drw.text(
            (hx0 + 14, hy0 + 344),
            f"VALIDATED CLK: {hil['validated_pl_clock_mhz']:.2f} MHz | WNS +{hil['post_route_wns_ns']:.3f} ns",
            font=f_mono, fill=(65, 245, 175, 255),
        )
        drw.text(
            (hx0 + 14, hy0 + 366),
            f"DIGITAL WEIGHT HIL (NO OTA 15 GHz RF TRANSCEIVER)",
            font=f_small, fill=(180, 205, 225, 235),
        )

        # Bottom Attribution Bar
        drw.rounded_rectangle([28, 1020, 1892, 1062], radius=10, fill=(10, 16, 28, 200), outline=(80, 115, 150, 145), width=1)
        footer = (
            "Ansys HFSS 2025 R2 (8-Port 2-Tile Subarray)   ·   NVIDIA Sionna RT 2.2 (256-Radiator 3D Ray Trace)   ·   "
            "MATLAB R2025a & Simulink HDL Coder   ·   Live AMD Zynq UltraScale+ AUP-ZU3   ·   Blender 5.2 Cycles OptiX"
        )
        drw.text((44, 1032), footer, font=f_small, fill=(210, 225, 240, 240))

        Image.alpha_composite(base, ov).convert("RGB").save(COMP_DIR / f"comp_{f:04d}.png", quality=95)

    ff = find_ffmpeg()
    mp4_out = HERE / "nearfield_15g_aup_zu3_austin_1080p.mp4"
    subprocess.run(
        [ff, "-y", "-framerate", "24", "-i", str(COMP_DIR / "comp_%04d.png"),
         "-c:v", "libx264", "-crf", "16", "-preset", "slow", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(mp4_out)],
        check=True,
    )
    print(f"[Stage 6c — Project #4] Encoded 1080p CRF-16 MP4: {mp4_out} ({mp4_out.stat().st_size / 1e6:.2f} MB)", flush=True)

    gif_out = DOCS_DIR / "nearfield_aup_zu3_preview.gif"
    pal_png = COMP_DIR / "palette.png"
    vf = "fps=6,scale=500:-1:flags=lanczos"
    subprocess.run([ff, "-y", "-framerate", "24", "-i", str(COMP_DIR / "comp_%04d.png"),
                    "-vf", f"{vf},palettegen=max_colors=88", str(pal_png)], check=True)
    subprocess.run([ff, "-y", "-framerate", "24", "-i", str(COMP_DIR / "comp_%04d.png"),
                    "-i", str(pal_png), "-lavfi", f"{vf} [x]; [x][1:v] paletteuse=dither=bayer:bayer_scale=3",
                    str(gif_out)], check=True)
    print(f"[Stage 6c — Project #4] Encoded GitHub README GIF: {gif_out} ({gif_out.stat().st_size / 1e6:.2f} MB)", flush=True)


if __name__ == "__main__":
    main()
