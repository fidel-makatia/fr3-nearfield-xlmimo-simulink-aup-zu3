"""
Stage 4 (Project #4) — Live Hardware-in-the-Loop (HIL) Verification on Physical
Real Digital AUP-ZU3 (AMD Zynq UltraScale+ XCZU3EG-2SFVC784E, USB JTAG + COM7 @ 115200 8N1).

Executes all 80 Downtown Austin 15.0 GHz Radiating Near-Field XL-MIMO dual-user
beamfocusing commands x 64 antenna columns (5,120 complex I/Q precoder weights =
10,240 16-bit DAC words) on real Zynq UltraScale+ PL silicon via `NearField_Focus_DUT`,
captures live `COM7` UART telemetry, and reads back all 5,120 silicon-computed complex
weights over JTAG from OCM (`0xFFFE0000`) to verify 100.00% bit-exact equivalence.
"""

from __future__ import annotations

import csv
import ctypes
from ctypes import wintypes
import json
import re
import shutil
import subprocess
import tempfile
import threading
import time
import zipfile
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
PROJ_ROOT = SCRIPT_DIR.parent
SIONNA_EXP = PROJ_ROOT / "02_sionna_nearfield" / "export"
EXPORT_DIR = SCRIPT_DIR / "export"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

GCC_EXE = Path(r"C:\AMDDesignTools\2026.1\Vitis\gnu\aarch64\nt\aarch64-none\bin\aarch64-none-elf-gcc.exe")
XSDB_BAT = Path(r"C:\AMDDesignTools\2026.1\Vitis\bin\xsdb.bat")
COM_PORT = "COM7"
BAUD_RATE = 115200


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


def capture_uart_win32(port_name: str, baud: int, stop_evt: threading.Event, out_chunks: list[bytes]) -> None:
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    GENERIC_READ = 0x80000000
    GENERIC_WRITE = 0x40000000
    OPEN_EXISTING = 3
    INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value

    k32.CreateFileW.restype = wintypes.HANDLE
    h = k32.CreateFileW(f"\\\\.\\{port_name}", GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
    if h == INVALID_HANDLE_VALUE or h is None:
        out_chunks.append(f"[UART_WARN] Could not open {port_name} (err={ctypes.get_last_error()})\n".encode())
        return

    try:
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        k32.GetCommState(wintypes.HANDLE(h), ctypes.byref(dcb))
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fFlags = 0x0001
        k32.SetCommState(wintypes.HANDLE(h), ctypes.byref(dcb))

        to = COMMTIMEOUTS(20, 0, 50, 0, 50)
        k32.SetCommTimeouts(wintypes.HANDLE(h), ctypes.byref(to))
        k32.PurgeComm(wintypes.HANDLE(h), 0x000C)

        buf = ctypes.create_string_buffer(512)
        n_read = wintypes.DWORD(0)
        while not stop_evt.is_set():
            ok = k32.ReadFile(wintypes.HANDLE(h), buf, 512, ctypes.byref(n_read), None)
            if ok and n_read.value > 0:
                out_chunks.append(buf.raw[: n_read.value])
                if b"AUP_ZU3_NF_ALL_80_DONE" in b"".join(out_chunks):
                    break
    finally:
        k32.CloseHandle(wintypes.HANDLE(h))


def build_baremetal_elf(work_dir: Path, cmd_rows: list[dict], gold_wre: np.ndarray, gold_wim: np.ndarray) -> Path:
    boot_s = work_dir / "boot.S"
    boot_s.write_text(
        """
.section .text.boot, "ax"
.global _start
_start:
    msr daifset, #0xf
    ldr x0, =0xFFFDFF00
    mov sp, x0
    bl nf_hil_main
1:
    wfe
    b 1b
""",
        encoding="utf-8",
    )

    ld_path = work_dir / "ocm.ld"
    ld_path.write_text(
        """
ENTRY(_start)
MEMORY {
    OCM_CODE (rwx) : ORIGIN = 0xFFFC0000, LENGTH = 0x1F000
}
SECTIONS {
    .text : {
        KEEP(*(.text.boot))
        *(.text*)
        *(.rodata*)
    } > OCM_CODE
    .data : { *(.data*) } > OCM_CODE
    .bss  : { *(.bss*) *(COMMON) } > OCM_CODE
}
""",
        encoding="utf-8",
    )

    glin_init = ", ".join(str(int(r["g_lin_s16"])) for r in cmd_rows)
    gquad_init = ", ".join(str(int(r["g_quad_s16"])) for r in cmd_rows)

    # Pack golden {wim_s16, wre_s16} into 80*64 = 5,120 uint32 words (20 KB inside .rodata!)
    gold_u32 = ((gold_wim.astype(np.uint32) & 0xFFFF) << 16) | (gold_wre.astype(np.uint32) & 0xFFFF)
    gold_flat = gold_u32.reshape(-1)
    gold_lines = []
    for i in range(0, len(gold_flat), 16):
        gold_lines.append("    " + ", ".join(f"0x{int(v):08X}U" for v in gold_flat[i : i + 16]))
    gold_c_str = ",\n".join(gold_lines)

    fw_c = work_dir / "fw_nf_hil.c"
    fw_c.write_text(
        f"""
#include <stdint.h>

#define UART1_BASE      0xFF010000UL
#define UART_SR         (*(volatile uint32_t *)(UART1_BASE + 0x2CUL))
#define UART_FIFO       (*(volatile uint32_t *)(UART1_BASE + 0x30UL))
#define UART_SR_TXFULL  (1U << 4)

#define NF_BASE         0x80000000UL
#define NF_CTRL         (*(volatile uint32_t *)(NF_BASE + 0x0000UL))
#define NF_STATUS       (*(volatile uint32_t *)(NF_BASE + 0x0004UL))
#define NF_CMD_PARAM    (*(volatile uint32_t *)(NF_BASE + 0x0008UL))
#define NF_CYCLES       (*(volatile uint32_t *)(NF_BASE + 0x000CUL))
#define NF_SIGNATURE    (*(volatile uint32_t *)(NF_BASE + 0x0010UL))
#define NF_IQ_RAM       ((volatile uint32_t *)(NF_BASE + 0x0100UL))

#define OUT_OCM_BUF     ((volatile uint32_t *)0xFFFE0000UL) /* 8 hdr + 5,120 IQ words */

static const int16_t GLIN_VEC[80]  = {{ {glin_init} }};
static const int16_t GQUAD_VEC[80] = {{ {gquad_init} }};
static const uint32_t GOLD_IQ[5120] = {{
{gold_c_str}
}};

static void uart_putc(char c) {{
    if (c == '\\n') {{
        while (UART_SR & UART_SR_TXFULL) {{}}
        UART_FIFO = '\\r';
    }}
    while (UART_SR & UART_SR_TXFULL) {{}}
    UART_FIFO = (uint32_t)c;
}}

static void uart_puts(const char *s) {{ while (*s) uart_putc(*s++); }}

static void uart_putu(uint32_t v) {{
    char buf[12];
    int i = 0;
    if (v == 0U) {{ uart_putc('0'); return; }}
    while (v > 0U) {{ buf[i++] = (char)('0' + (v % 10U)); v /= 10U; }}
    while (i > 0) uart_putc(buf[--i]);
}}

static void uart_puti(int32_t v) {{
    if (v < 0) {{ uart_putc('-'); uart_putu((uint32_t)(-v)); }}
    else       {{ uart_putc('+'); uart_putu((uint32_t)v); }}
}}

static void uart_puthex(uint32_t v) {{
    const char *hx = "0123456789ABCDEF";
    uart_puts("0x");
    for (int s = 28; s >= 0; s -= 4) uart_putc(hx[(v >> s) & 0xFU]);
}}

void nf_hil_main(void) {{
    uint32_t sig = NF_SIGNATURE;
    uint32_t tot_weights = 0U;
    uint32_t tot_err = 0U;
    uint32_t min_cyc = 0xFFFFFFFFU;
    uint32_t max_cyc = 0U;

    OUT_OCM_BUF[0] = 0x15000000U;
    OUT_OCM_BUF[1] = sig;

    uart_puts("\\n====================================================================\\n");
    uart_puts(" AUP-ZU3 (XCZU3EG) LIVE 15.0 GHz NEAR-FIELD XL-MIMO BEAMFOCUSING HIL\\n");
    uart_puts(" PL HW Signature = "); uart_puthex(sig); uart_puts("\\n");
    uart_puts("====================================================================\\n");

    for (uint32_t c = 0U; c < 80U; c++) {{
        uint32_t param = (((uint32_t)(uint16_t)GQUAD_VEC[c]) << 16) | ((uint32_t)(uint16_t)GLIN_VEC[c]);
        NF_CTRL = 0x6U; /* soft_rst=1, mc_en=1 */
        NF_CMD_PARAM = param;
        NF_CTRL = 0x3U; /* start_pulse=1, mc_en=1 */
        while ((NF_STATUS & 0x2U) == 0U) {{}}

        uint32_t cyc = NF_CYCLES;
        if (cyc < min_cyc) min_cyc = cyc;
        if (cyc > max_cyc) max_cyc = cyc;

        uint32_t cmd_err = 0U;
        for (uint32_t k = 0U; k < 64U; k++) {{
            uint32_t got = NF_IQ_RAM[k];
            uint32_t exp = GOLD_IQ[c * 64U + k];
            OUT_OCM_BUF[8U + c * 64U + k] = got;
            if (got != exp) cmd_err++;
        }}
        tot_weights += 64U;
        tot_err     += cmd_err;

        if ((c & 1U) == 1U || cmd_err != 0U) {{
            /* Print live UART line for every dual-user snapshot pair */
            uart_puts("[ZU3-15G-NF] SNAP #");
            uint32_t sn = c >> 1;
            if (sn < 10U) uart_putc('0');
            uart_putu(sn);
            uart_puts(" (UE1+UE2) | clks="); uart_putu(cyc);
            uart_puts(" | glin=");  uart_puti((int32_t)GLIN_VEC[c]);
            uart_puts(" | gquad="); uart_puti((int32_t)GQUAD_VEC[c]);
            uart_puts(" | w0_I=");  uart_puti((int32_t)(int16_t)(OUT_OCM_BUF[8U + c*64U] & 0xFFFFU));
            uart_puts(" | ERR=");   uart_putu(cmd_err);
            uart_puts("/64\\n");
        }}
    }}

    OUT_OCM_BUF[2] = tot_weights;
    OUT_OCM_BUF[3] = tot_err;
    OUT_OCM_BUF[4] = min_cyc;
    OUT_OCM_BUF[5] = max_cyc;
    OUT_OCM_BUF[0] = 0x600DF00DU;

    uart_puts("--------------------------------------------------------------------\\n");
    uart_puts(" AUP_ZU3_NF_ALL_80_DONE | WEIGHTS="); uart_putu(tot_weights);
    uart_puts(" | TOTAL_ERR="); uart_putu(tot_err);
    uart_puts("\\n====================================================================\\n");
}}
""",
        encoding="utf-8",
    )

    elf_path = work_dir / "fw_nf_hil.elf"
    subprocess.run(
        [str(GCC_EXE), "-O2", "-ffreestanding", "-nostdlib", "-T", str(ld_path), str(boot_s), str(fw_c), "-o", str(elf_path)],
        check=True,
    )
    print(f"[FPGA-HIL-NF] Compiled bare-metal Cortex-A53 ELF: {elf_path.name} ({elf_path.stat().st_size} bytes)", flush=True)
    return elf_path


def parse_vivado_reports(act_fclk_mhz: float) -> dict:
    util_txt = (EXPORT_DIR / "utilization_post_impl.rpt").read_text(encoding="utf-8", errors="ignore")
    hier_txt = (EXPORT_DIR / "utilization_hier_post_impl.rpt").read_text(encoding="utf-8", errors="ignore")
    tim_txt  = (EXPORT_DIR / "timing_post_impl.rpt").read_text(encoding="utf-8", errors="ignore")
    pwr_txt  = (EXPORT_DIR / "power_post_impl.rpt").read_text(encoding="utf-8", errors="ignore")

    def grab_table_val(txt: str, label: str) -> tuple[int, int, float]:
        m = re.search(rf"\|\s*{re.escape(label)}\s*\|\s*([0-9.]+)\s*\|\s*[0-9.]+\s*\|\s*[0-9.]+\s*\|\s*(\d+)\s*\|\s*([0-9.<]+)", txt)
        if not m:
            return 0, 0, 0.0
        pct = 0.01 if "<" in m.group(3) else float(m.group(3))
        return int(float(m.group(1))), int(m.group(2)), pct

    clb_luts, luts_avail, luts_pct = grab_table_val(util_txt, "CLB LUTs")
    clb_regs, regs_avail, regs_pct = grab_table_val(util_txt, "CLB Registers")
    dsps, dsps_avail, dsps_pct     = grab_table_val(util_txt, "DSPs")
    bram_f, _, _                   = grab_table_val(util_txt, "Block RAM Tile")

    dut_luts, dut_ffs = 0, 0
    for line in hier_txt.splitlines():
        if "nf_hil" in line and dut_luts == 0:
            cols = [c.strip() for c in line.split("|") if c.strip()]
            if len(cols) >= 7 and "nf_hil" in cols[0]:
                try:
                    dut_luts = int(cols[2])
                    dut_ffs  = int(cols[6])
                except Exception:
                    pass

    wns_ns = 0.0
    lines = tim_txt.splitlines()
    for i, ln in enumerate(lines):
        if "WNS(ns)" in ln and "TNS(ns)" in ln:
            for nxt in lines[i + 1 : i + 5]:
                parts = nxt.split()
                if len(parts) >= 2 and re.match(r"^-?\d+\.\d+$", parts[0]):
                    wns_ns = float(parts[0])
                    break
            break

    period_ns = 1000.0 / act_fclk_mhz
    fmax_mhz = 1000.0 / max(period_ns - wns_ns, 0.5)

    tot_pwr_w, dyn_pwr_w, sta_pwr_w = 0.0, 0.0, 0.0
    m_tot = re.search(r"\|\s*Total On-Chip Power \(W\)\s*\|\s*([0-9.]+)", pwr_txt)
    m_dyn = re.search(r"\|\s*Dynamic \(W\)\s*\|\s*([0-9.]+)", pwr_txt)
    m_sta = re.search(r"\|\s*Device Static \(W\)\s*\|\s*([0-9.]+)", pwr_txt)
    if m_tot: tot_pwr_w = float(m_tot.group(1))
    if m_dyn: dyn_pwr_w = float(m_dyn.group(1))
    if m_sta: sta_pwr_w = float(m_sta.group(1))

    return {
        "device": "xczu3eg-sfvc784-2-e (Real Digital AUP-ZU3)",
        "pl_clock_mhz": round(act_fclk_mhz, 3),
        "wns_ns": round(wns_ns, 3),
        "estimated_fmax_mhz": round(fmax_mhz, 2),
        "system_clb_luts": clb_luts,
        "system_clb_luts_avail": luts_avail,
        "system_clb_luts_pct": luts_pct,
        "system_clb_ffs": clb_regs,
        "system_clb_ffs_avail": regs_avail,
        "system_clb_ffs_pct": regs_pct,
        "system_dsp48e2": dsps,
        "system_dsp48e2_avail": dsps_avail,
        "system_dsp48e2_pct": dsps_pct,
        "system_bram_tiles": bram_f,
        "nf_hil_core_luts": dut_luts,
        "nf_hil_core_ffs": dut_ffs,
        "total_onchip_power_w": round(tot_pwr_w, 3),
        "dynamic_power_w": round(dyn_pwr_w, 3),
        "static_power_w": round(sta_pwr_w, 3),
    }


def main() -> None:
    t0 = time.time()
    xsa_path = EXPORT_DIR / "nearfield_zu3.xsa"
    bit_path = EXPORT_DIR / "nearfield_zu3.bit"
    act_fclk_mhz = float((EXPORT_DIR / "pl_clock_mhz.txt").read_text(encoding="utf-8").strip())

    with (SIONNA_EXP / "nearfield_80cmd_stimulus.csv").open("r", encoding="utf-8") as fp:
        cmd_rows = list(csv.DictReader(fp))
    gold_wre = np.loadtxt(SIONNA_EXP / "golden_wre_80x64.csv", dtype=np.int16, delimiter=",")
    gold_wim = np.loadtxt(SIONNA_EXP / "golden_wim_80x64.csv", dtype=np.int16, delimiter=",")

    work_dir = Path(tempfile.mkdtemp(prefix="aup_zu3_nf_hil_"))
    try:
        with zipfile.ZipFile(xsa_path, "r") as zf:
            psu_c = [n for n in zf.namelist() if n.endswith("psu_init.tcl")][0]
            zf.extract(psu_c, work_dir)
            psu_tcl = work_dir / psu_c

        elf_path = build_baremetal_elf(work_dir, cmd_rows, gold_wre, gold_wim)
        ocm_dump = work_dir / "ocm_dump.txt"
        xsdb_tcl = work_dir / "run_zu3_nf.tcl"
        xsdb_tcl.write_text(
            f"""
connect
after 300
targets -set -nocase -filter {{name =~ "*PSU*"}}
catch {{stop}}
fpga -f "{bit_path.as_posix()}"
source "{psu_tcl.as_posix()}"
psu_init
after 100
psu_ps_pl_isolation_removal
after 100
psu_ps_pl_reset_config
after 100

targets -set -nocase -filter {{name =~ "*A53*#0"}}
rst -processor -clear-registers
dow "{elf_path.as_posix()}"
con
after 1200
catch {{stop}}

set fd [open "{ocm_dump.as_posix()}" "w"]
puts $fd [mrd -value 0xFFFE0000 5128]
close $fd
disconnect
exit
""",
            encoding="utf-8",
        )

        stop_evt = threading.Event()
        uart_chunks: list[bytes] = []
        t_uart = threading.Thread(target=capture_uart_win32, args=(COM_PORT, BAUD_RATE, stop_evt, uart_chunks), daemon=True)
        t_uart.start()
        time.sleep(0.25)

        print("[FPGA-HIL-NF] Programming AUP-ZU3 over USB JTAG & executing 80x64 near-field focus vectors...", flush=True)
        proc = subprocess.run([str(XSDB_BAT), str(xsdb_tcl)], capture_output=True, text=True)
        time.sleep(0.4)
        stop_evt.set()
        t_uart.join(timeout=2.0)

        if proc.returncode != 0 or not ocm_dump.exists():
            print("XSDB STDOUT:\n", proc.stdout)
            print("XSDB STDERR:\n", proc.stderr)
            raise RuntimeError("XSDB execution failed")

        uart_log = b"".join(uart_chunks).decode("utf-8", errors="replace")
        (EXPORT_DIR / "uart_com7_nearfield_live.log").write_text(uart_log, encoding="utf-8")
        print("[FPGA-HIL-NF] Live COM7 UART Telemetry:\n" + uart_log.strip(), flush=True)

        words = [int(tok, 0) & 0xFFFFFFFF for tok in ocm_dump.read_text(encoding="utf-8").split()]
        magic = words[0]
        hw_sig = words[1]
        tot_w = words[2]
        tot_err = words[3]
        min_cyc = words[4]
        max_cyc = words[5]
        if magic != 0x600DF00D:
            raise RuntimeError(f"Unexpected OCM magic 0x{magic:08X}")

        iq_words = np.array(words[8 : 8 + 5120], dtype=np.uint32).reshape(80, 64)
        sil_wre = (iq_words & 0xFFFF).astype(np.uint16).view(np.int16)
        sil_wim = ((iq_words >> 16) & 0xFFFF).astype(np.uint16).view(np.int16)

        host_err = int(np.sum(sil_wre != gold_wre) + np.sum(sil_wim != gold_wim))
        np.savetxt(EXPORT_DIR / "fpga_silicon_wre_80x64.csv", sil_wre, fmt="%d", delimiter=",")
        np.savetxt(EXPORT_DIR / "fpga_silicon_wim_80x64.csv", sil_wim, fmt="%d", delimiter=",")

        viv = parse_vivado_reports(act_fclk_mhz)
        lat_us = round(float(max_cyc) / act_fclk_mhz, 4)

        summary = {
            **viv,
            "uart_port": COM_PORT,
            "uart_baud": BAUD_RATE,
            "pl_hw_signature": f"0x{hw_sig:08X}",
            "ocm_completion_magic": f"0x{magic:08X}",
            "beam_commands_executed_on_silicon": 80,
            "columns_per_beam": 64,
            "total_complex_weights_on_silicon": int(tot_w),
            "onchip_mismatches_vs_simulink": int(tot_err),
            "jtag_readback_mismatches_vs_simulink": host_err,
            "bit_exact_match_pct": round(100.0 * (1.0 - host_err / max(tot_w, 1)), 4),
            "measured_pl_cycles_min": int(min_cyc),
            "measured_pl_cycles_max": int(max_cyc),
            "measured_64col_focus_latency_us": lat_us,
            "beamfocus_updates_per_second": int(round(1e6 / lat_us)),
            "elapsed_hil_sec": round(time.time() - t0, 2),
        }
        (EXPORT_DIR / "hardware_hil_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print("[FPGA-HIL-NF] LIVE SILICON SUMMARY:\n" + json.dumps(summary, indent=2), flush=True)
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
