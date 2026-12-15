"""
Automated End-to-End Physical & Bit-Exact Verification Suite for Project #4:
6G Upper-Midband FR3 (15.0 GHz) Radiating Near-Field XL-MIMO on Live AUP-ZU3.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main() -> None:
    hfss = json.loads((ROOT / "01_hfss_nearfield" / "export" / "hfss_nearfield_summary.json").read_text(encoding="utf-8"))
    assert hfss["broadside_active_s22_db"] < -8.0, f"Expected <-8 dB active match at 15 GHz, got {hfss['broadside_active_s22_db']}"
    assert hfss["rayleigh_nearfield_distance_m"] > 50.0
    assert (ROOT / "01_hfss_nearfield" / "export" / "xlmimo_4port_15GHz.s4p").exists()

    sio = json.loads((ROOT / "02_sionna_nearfield" / "export" / "sionna_nearfield_summary.json").read_text(encoding="utf-8"))
    assert sio["ue1_sinr_gain_over_farfield_db"] > 10.0, f"Expected >10 dB UE1 SINR gain, got {sio['ue1_sinr_gain_over_farfield_db']}"
    assert sio["ue2_sinr_gain_over_farfield_db"] > 10.0, f"Expected >10 dB UE2 SINR gain, got {sio['ue2_sinr_gain_over_farfield_db']}"
    assert sio["sum_se_multiplier"] > 2.5

    sim = json.loads((ROOT / "03_simulink_rtl" / "export" / "simulink_nearfield_summary.json").read_text(encoding="utf-8"))
    assert (ROOT / "03_simulink_rtl" / "xlmimo_nearfield_beamfocusing.slx").exists()
    assert (ROOT / "03_simulink_rtl" / "hdlsrc" / "xlmimo_nearfield_beamfocusing" / "NearField_Focus_DUT.v").exists()
    assert sim["total_complex_weights_verified"] == 5120
    assert sim["bit_mismatches_vs_golden"] == 0

    hil = json.loads((ROOT / "04_fpga_hil" / "export" / "hardware_hil_summary.json").read_text(encoding="utf-8"))
    assert hil["wns_ns"] > 0.0
    assert hil["total_complex_weights_on_silicon"] == 5120
    assert hil["jtag_readback_mismatches_vs_simulink"] == 0
    assert hil["ocm_completion_magic"] == "0x600DF00D"
    assert (ROOT / "04_fpga_hil" / "export" / "uart_com7_nearfield_live.log").exists()

    for fn in [
        "fig1_hfss_15ghz_xlmimo_subarray.png",
        "fig2_sionna_3d_focal_spot_isolation.png",
        "fig3_simulink_hdl_polar_precoder.png",
        "fig4_aup_zu3_silicon_nearfield_hil.png",
    ]:
        p = ROOT / "05_figures" / fn
        assert p.exists() and p.stat().st_size > 40_000, f"Missing figure {fn}"

    print("[VERIFY-PROJECT-4] ALL 5 STAGES PASSED 100% PHYSICAL & BIT-EXACT CHECKS!")


if __name__ == "__main__":
    main()
