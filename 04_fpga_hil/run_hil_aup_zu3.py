"""
Stage 4 (Project #4) — Live Hardware-in-the-Loop (HIL) Verification on Physical
Real Digital AUP-ZU3 (AMD Zynq UltraScale+ XCZU3EG-2SFVC784E, USB JTAG + COM7 @ 115200 8N1).

Hardware Scope & Scientific Discipline (Addressing Peer Audit):
  - Demonstrates and verifies the fixed-point digital polar-domain Fresnel beam-weight
    accelerator (`NearField_Focus_DUT`) synthesized onto Zynq UltraScale+ PL silicon.
    (Note: No over-the-air 15 GHz RF front-end or physical 256-antenna array is attached.)
  - Captures live silicon identity (`CSU_IDCODE` @ 0xFFCA0040 + USB-JTAG chain targets),
    validated post-route timing at 177.78 MHz (`WNS`, `WHS`, and timing-margin-estimated upper
    frequency), and Vivado vectorless power estimate.
  - Separately measures BOTH:
      1) Internal PL core 64-tile coefficient-generation latency (`NF_CYCLES` = 69 PL clocks
         = 0.3881 us -> 2.58 M internal weight-vectors/s core compute rate), AND
      2) True end-to-end PS<->PL AXI4-Lite transaction + PL compute + 64-word AXI readout
         round-trip latency measured live on Cortex-A53 via ARMv8-A hardware counters
         (`CNTPCT_EL0` / `CNTFRQ_EL0` and `PMCCNTR_EL0`).
  - Executes all 80 Downtown Austin 3-regime beamfocusing commands (5,120 complex weights
    dumped from OCM over JTAG and verified bit-for-bit on host) PLUS a live 1,000-command
    (64,000 complex weights -> 69,120 total weights!) full-range LFSR stress test with
    on-chip golden comparison and CRC-32 verification streamed live over `COM7` UART.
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
import zlib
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
                if b"AUP_ZU3_NF_STRESS_1080_DONE" in b"".join(out_chunks):
                    break
    finally:
        k32.CloseHandle(wintypes.HANDLE(h))


def host_stress_golden_crc32(mc_lut: np.ndarray, cos_rom: np.ndarray, sin_rom: np.ndarray, n_stress: int = 1000) -> int:
    """Compute exact host reference CRC-32 across all 1,000 x 64 = 64,000 LFSR stress-test weights."""
    lfsr = 0xACE12026
    words = np.zeros(n_stress * 64, dtype="<u4")
    for s in range(n_stress):
        lfsr ^= (lfsr << 13) & 0xFFFFFFFF
        lfsr ^= (lfsr >> 17) & 0xFFFFFFFF
        lfsr ^= (lfsr << 5) & 0xFFFFFFFF
        gl_u16 = lfsr & 0xFFFF
        gq_u16 = (lfsr >> 16) & 0xFFFF
        gl = int(gl_u16 - 65536) if gl_u16 >= 32768 else int(gl_u16)
        gq = int(gq_u16 - 65536) if gq_u16 >= 32768 else int(gq_u16)
        mc_en = (s & 3) != 0
        base = s * 64
        for k in range(64):
            mk = 2 * k - 63
            acc = (gl * mk + ((gq * mk * mk) >> 6) + (int(mc_lut[k]) if mc_en else 0)) & 0xFFFF
            addr = (acc >> 8) & 0xFF
            wr = int(cos_rom[addr]) & 0xFFFF
            wi = int(sin_rom[addr]) & 0xFFFF
            words[base + k] = ((wi << 16) | wr) & 0xFFFFFFFF
    return int(zlib.crc32(words.tobytes()) & 0xFFFFFFFF)


def build_baremetal_elf(
    work_dir: Path,
    cmd_rows: list[dict],
    gold_wre: np.ndarray,
    gold_wim: np.ndarray,
    mc_lut: np.ndarray,
    cos_rom: np.ndarray,
    sin_rom: np.ndarray,
) -> Path:
    boot_s = work_dir / "boot.S"
    boot_s.write_text(
        """
.section .text.boot, "ax"
.global _start
_start:
    msr daifset, #0xf
    ldr x0, =0xFFFDFF00
    mov sp, x0
    /* Load ZynqMP IOU_SCNTRS base_frequency_ID_register (0xFF260020 = 33,333,000 Hz) into CNTFRQ_EL0 */
    ldr x1, =0xFF260020
    ldr w1, [x1]
    msr cntfrq_el0, x1
    /* Enable ARMv8 PMU cycle counter PMCCNTR_EL0 */
    mrs x1, pmcr_el0
    orr x1, x1, #0x7
    msr pmcr_el0, x1
    mov x1, #(1 << 31)
    msr pmcntenset_el0, x1
    isb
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
    mc_init = ", ".join(str(int(x)) for x in mc_lut)
    cos_init = ", ".join(str(int(x)) for x in cos_rom)
    sin_init = ", ".join(str(int(x)) for x in sin_rom)

    gold_u32 = ((gold_wim.astype(np.uint32) & 0xFFFF) << 16) | (gold_wre.astype(np.uint32) & 0xFFFF)
    gold_flat = gold_u32.reshape(-1)
    gold_lines = ["    " + ", ".join(f"0x{int(v):08X}U" for v in gold_flat[i : i + 16]) for i in range(0, len(gold_flat), 16)]
    gold_c_str = ",\n".join(gold_lines)

    fw_c = work_dir / "fw_nf_hil.c"
    fw_c.write_text(
        f"""
#include <stdint.h>

#define UART1_BASE      0xFF010000UL
#define UART_SR         (*(volatile uint32_t *)(UART1_BASE + 0x2CUL))
#define UART_FIFO       (*(volatile uint32_t *)(UART1_BASE + 0x30UL))
#define UART_SR_TXFULL  (1U << 4)

#define CSU_IDCODE_REG  (*(volatile uint32_t *)0xFFCA0040UL)
#define CSU_VERSION_REG (*(volatile uint32_t *)0xFFCA0044UL)

#define NF_BASE         0x80000000UL
#define NF_CTRL         (*(volatile uint32_t *)(NF_BASE + 0x0000UL))
#define NF_STATUS       (*(volatile uint32_t *)(NF_BASE + 0x0004UL))
#define NF_CMD_PARAM    (*(volatile uint32_t *)(NF_BASE + 0x0008UL))
#define NF_CYCLES       (*(volatile uint32_t *)(NF_BASE + 0x000CUL))
#define NF_SIGNATURE    (*(volatile uint32_t *)(NF_BASE + 0x0010UL))
#define NF_IQ_RAM       ((volatile uint32_t *)(NF_BASE + 0x0100UL))

#define OUT_OCM_BUF     ((volatile uint32_t *)0xFFFE0000UL) /* 16 hdr + 5,120 IQ words */

static const int16_t GLIN_VEC[80]  = {{ {glin_init} }};
static const int16_t GQUAD_VEC[80] = {{ {gquad_init} }};
static const int16_t MC_LUT64[64]  = {{ {mc_init} }};
static const int16_t COS_ROM[256]  = {{ {cos_init} }};
static const int16_t SIN_ROM[256]  = {{ {sin_init} }};
static const uint32_t GOLD_IQ[5120] = {{
{gold_c_str}
}};

static inline uint64_t rd_cntpct(void) {{
    uint64_t v;
    __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(v));
    return v;
}}

static inline uint64_t rd_cntfrq(void) {{
    uint64_t v;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
}}

static inline uint64_t rd_pmccntr(void) {{
    uint64_t v;
    __asm__ volatile("isb; mrs %0, pmccntr_el0" : "=r"(v));
    return v;
}}

static uint32_t crc32_step(uint32_t crc, uint32_t word_le) {{
    for (int b = 0; b < 4; b++) {{
        uint8_t byte = (uint8_t)((word_le >> (8 * b)) & 0xFFU);
        crc ^= (uint32_t)byte;
        for (int k = 0; k < 8; k++) {{
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
        }}
    }}
    return crc;
}}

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
    uint32_t csu_id = CSU_IDCODE_REG;
    uint32_t csu_ver = CSU_VERSION_REG;
    uint32_t cnt_frq = (uint32_t)rd_cntfrq();
    uint32_t tot_weights = 0U;
    uint32_t tot_err = 0U;
    uint32_t min_cyc = 0xFFFFFFFFU;
    uint32_t max_cyc = 0U;

    OUT_OCM_BUF[0] = 0x15000000U;
    OUT_OCM_BUF[1] = sig;

    uart_puts("\\n====================================================================\\n");
    uart_puts(" AUP-ZU3 (XCZU3EG) LIVE 15.0 GHz NEAR-FIELD DIGITAL ACCELERATOR HIL\\n");
    uart_puts(" PL Signature = "); uart_puthex(sig);
    uart_puts(" | ZynqMP CSU_IDCODE = "); uart_puthex(csu_id);
    uart_puts(" | CNTFRQ = "); uart_putu(cnt_frq); uart_puts(" Hz\\n");
    uart_puts("====================================================================\\n");

    /* Measure dispatch-only PS->PL AXI4-Lite write + 69-clk PL compute + done-poll across 80 commands */
    uint64_t t_disp_start = rd_cntpct();
    for (uint32_t c = 0U; c < 80U; c++) {{
        uint32_t param = (((uint32_t)(uint16_t)GQUAD_VEC[c]) << 16) | ((uint32_t)(uint16_t)GLIN_VEC[c]);
        NF_CTRL = 0x6U;
        NF_CMD_PARAM = param;
        NF_CTRL = 0x3U;
        while ((NF_STATUS & 0x2U) == 0U) {{}}
    }}
    uint64_t t_disp_ticks = rd_cntpct() - t_disp_start;

    uint64_t t_batch_start = rd_cntpct();
    uint64_t pmc_batch_start = rd_pmccntr();

    for (uint32_t c = 0U; c < 80U; c++) {{
        uint32_t param = (((uint32_t)(uint16_t)GQUAD_VEC[c]) << 16) | ((uint32_t)(uint16_t)GLIN_VEC[c]);
        NF_CTRL = 0x6U; /* soft_rst=1, mc_en=1 */
        NF_CMD_PARAM = param;
        NF_CTRL = 0x3U; /* start_pulse=1, mc_en=1 */
        while ((NF_STATUS & 0x2U) == 0U) {{}}

        uint32_t cyc = NF_CYCLES;
        if (cyc < min_cyc) min_cyc = cyc;
        if (cyc > max_cyc) max_cyc = cyc;

        for (uint32_t k = 0U; k < 64U; k++) {{
            OUT_OCM_BUF[16U + c * 64U + k] = NF_IQ_RAM[k];
        }}
    }}

    uint64_t t_batch_ticks = rd_cntpct() - t_batch_start;
    uint64_t pmc_batch_cycs = rd_pmccntr() - pmc_batch_start;

    /* Verify all 80x64 = 5,120 captured silicon weights and log all 40 dual-user snapshots */
    for (uint32_t c = 0U; c < 80U; c++) {{
        uint32_t cmd_err = 0U;
        for (uint32_t k = 0U; k < 64U; k++) {{
            if (OUT_OCM_BUF[16U + c * 64U + k] != GOLD_IQ[c * 64U + k]) cmd_err++;
        }}
        tot_weights += 64U;
        tot_err += cmd_err;
        if ((c & 1U) == 1U || cmd_err != 0U) {{
            uart_puts("[ZU3-15G-NF] SNAP #");
            uint32_t sn = c >> 1;
            if (sn < 10U) uart_putc('0');
            uart_putu(sn);
            uart_puts(" (UE1+UE2) | pl_clks="); uart_putu(max_cyc);
            uart_puts(" | glin=");  uart_puti((int32_t)GLIN_VEC[c]);
            uart_puts(" | gquad="); uart_puti((int32_t)GQUAD_VEC[c]);
            uart_puts(" | w0_I=");  uart_puti((int32_t)(int16_t)(OUT_OCM_BUF[16U + c*64U] & 0xFFFFU));
            uart_puts(" | ERR=");   uart_putu(cmd_err);
            uart_puts("/64\\n");
        }}
    }}

    /* Phase 2: Live On-Silicon 1,000-Command (64,000 Weights) Full-Range LFSR Stress Test */
    uint32_t lfsr = 0xACE12026U;
    uint32_t stress_err = 0U;
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t s = 0U; s < 1000U; s++) {{
        lfsr ^= (lfsr << 13);
        lfsr ^= (lfsr >> 17);
        lfsr ^= (lfsr << 5);
        int16_t gl = (int16_t)(lfsr & 0xFFFFU);
        int16_t gq = (int16_t)((lfsr >> 16) & 0xFFFFU);
        uint32_t mc_en = ((s & 3U) != 0U) ? 1U : 0U;

        NF_CTRL = 0x4U | (mc_en << 1);
        NF_CMD_PARAM = lfsr;
        NF_CTRL = 0x1U | (mc_en << 1);
        while ((NF_STATUS & 0x2U) == 0U) {{}}

        for (uint32_t k = 0U; k < 64U; k++) {{
            uint32_t got = NF_IQ_RAM[k];
            crc = crc32_step(crc, got);

            int32_t mk = 2 * (int32_t)k - 63;
            int32_t qterm = ((int32_t)gq * (mk * mk)) >> 6;
            int32_t mct = mc_en ? (int32_t)MC_LUT64[k] : 0;
            uint32_t addr = (((uint32_t)((int32_t)gl * mk + qterm + mct)) & 0xFFFFU) >> 8;
            uint32_t exp = (((uint32_t)(uint16_t)SIN_ROM[addr]) << 16) | ((uint32_t)(uint16_t)COS_ROM[addr]);
            if (got != exp) stress_err++;
        }}
    }}
    crc ^= 0xFFFFFFFFU;

    OUT_OCM_BUF[2]  = tot_weights;
    OUT_OCM_BUF[3]  = tot_err;
    OUT_OCM_BUF[4]  = min_cyc;
    OUT_OCM_BUF[5]  = max_cyc;
    OUT_OCM_BUF[6]  = csu_id;
    OUT_OCM_BUF[7]  = csu_ver;
    OUT_OCM_BUF[8]  = cnt_frq;
    OUT_OCM_BUF[9]  = (uint32_t)t_batch_ticks;
    OUT_OCM_BUF[10] = (uint32_t)pmc_batch_cycs;
    OUT_OCM_BUF[11] = 64000U;
    OUT_OCM_BUF[12] = stress_err;
    OUT_OCM_BUF[13] = crc;
    OUT_OCM_BUF[14] = (uint32_t)t_disp_ticks;
    OUT_OCM_BUF[0]  = 0x600DF00DU;

    uart_puts("--------------------------------------------------------------------\\n");
    uart_puts(" AUP_ZU3_NF_ALL_80_DONE | TRAJ_WEIGHTS="); uart_putu(tot_weights);
    uart_puts(" | TRAJ_ERR="); uart_putu(tot_err);
    uart_puts(" | DISP_80_TICKS="); uart_putu((uint32_t)t_disp_ticks);
    uart_puts(" | E2E_80BEAM_TICKS="); uart_putu((uint32_t)t_batch_ticks);
    uart_puts("\\n AUP_ZU3_NF_STRESS_1080_DONE | STRESS_WEIGHTS=64000 | STRESS_ERR=");
    uart_putu(stress_err);
    uart_puts(" | CRC32="); uart_puthex(crc);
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

    wns_ns, whs_ns = 0.0, 0.0
    lines = tim_txt.splitlines()
    for i, ln in enumerate(lines):
        if "WNS(ns)" in ln and "TNS(ns)" in ln:
            for nxt in lines[i + 1 : i + 5]:
                parts = nxt.split()
                if len(parts) >= 6 and re.match(r"^-?\d+\.\d+$", parts[0]):
                    wns_ns = float(parts[0])
                    whs_ns = float(parts[4])
                    break
            break

    period_ns = 1000.0 / act_fclk_mhz
    fmax_est_mhz = 1000.0 / max(period_ns - wns_ns, 0.5)

    tot_pwr_w, dyn_pwr_w, sta_pwr_w = 0.0, 0.0, 0.0
    m_tot = re.search(r"\|\s*Total On-Chip Power \(W\)\s*\|\s*([0-9.]+)", pwr_txt)
    m_dyn = re.search(r"\|\s*Dynamic \(W\)\s*\|\s*([0-9.]+)", pwr_txt)
    m_sta = re.search(r"\|\s*Device Static \(W\)\s*\|\s*([0-9.]+)", pwr_txt)
    if m_tot: tot_pwr_w = float(m_tot.group(1))
    if m_dyn: dyn_pwr_w = float(m_dyn.group(1))
    if m_sta: sta_pwr_w = float(m_sta.group(1))

    return {
        "evaluation_domain": "LIVE_PHYSICAL_FPGA_DIGITAL_ACCELERATOR_HIL (Digital Beam-Weight Computation Only; No Over-The-Air 15 GHz RF Front-End)",
        "device": "xczu3eg-sfvc784-2-e (Real Digital AUP-ZU3)",
        "validated_pl_clock_mhz": round(act_fclk_mhz, 3),
        "post_route_wns_ns": round(wns_ns, 3),
        "post_route_whs_ns": round(whs_ns, 3),
        "timing_slack_estimated_fmax_mhz": round(fmax_est_mhz, 2),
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
        "vivado_vectorless_power_est_total_w": round(tot_pwr_w, 3),
        "vivado_vectorless_power_est_dynamic_w": round(dyn_pwr_w, 3),
        "vivado_vectorless_power_est_static_w": round(sta_pwr_w, 3),
    }


def main() -> None:
    t0 = time.time()
    xsa_path = EXPORT_DIR / "nearfield_zu3.xsa"
    bit_path = EXPORT_DIR / "nearfield_zu3.bit"
    act_fclk_mhz = float((EXPORT_DIR / "pl_clock_mhz.txt").read_text(encoding="utf-8").strip())

    with (SIONNA_EXP / "nearfield_80cmd_stimulus.csv").open("r", encoding="utf-8") as fp:
        cmd_rows = list(csv.DictReader(fp))
    with (SIONNA_EXP / "hfss_mc_rom64_sincos256.csv").open("r", encoding="utf-8") as fp:
        rom_rows = list(csv.DictReader(fp))

    mc_lut = np.array([int(r["mc_lut_s16"]) for r in rom_rows[:64]], dtype=np.int16)
    cos_rom = np.array([int(r["cos_rom_s16"]) for r in rom_rows[:256]], dtype=np.int16)
    sin_rom = np.array([int(r["sin_rom_s16"]) for r in rom_rows[:256]], dtype=np.int16)

    gold_wre = np.loadtxt(SIONNA_EXP / "golden_wre_80x64.csv", dtype=np.int16, delimiter=",")
    gold_wim = np.loadtxt(SIONNA_EXP / "golden_wim_80x64.csv", dtype=np.int16, delimiter=",")
    exp_stress_crc32 = host_stress_golden_crc32(mc_lut, cos_rom, sin_rom, n_stress=1000)

    work_dir = Path(tempfile.mkdtemp(prefix="aup_zu3_nf_hil_"))
    try:
        with zipfile.ZipFile(xsa_path, "r") as zf:
            psu_c = [n for n in zf.namelist() if n.endswith("psu_init.tcl")][0]
            zf.extract(psu_c, work_dir)
            psu_tcl = work_dir / psu_c

        elf_path = build_baremetal_elf(work_dir, cmd_rows, gold_wre, gold_wim, mc_lut, cos_rom, sin_rom)
        ocm_dump = work_dir / "ocm_dump.txt"
        jtag_info = work_dir / "jtag_targets.txt"
        xsdb_tcl = work_dir / "run_zu3_nf.tcl"
        xsdb_tcl.write_text(
            f"""
connect
after 300
set fjt [open "{jtag_info.as_posix()}" "w"]
puts $fjt [jtag targets]
puts $fjt "---"
puts $fjt [targets]
close $fjt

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
after 1800
catch {{stop}}

set fd [open "{ocm_dump.as_posix()}" "w"]
puts $fd [mrd -value 0xFFFE0000 5136]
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

        print("[FPGA-HIL-NF] Programming physical Real Digital AUP-ZU3 over USB JTAG & running 1,080 beams (69,120 weights)...", flush=True)
        proc = subprocess.run([str(XSDB_BAT), str(xsdb_tcl)], capture_output=True, text=True)
        time.sleep(0.4)
        stop_evt.set()
        t_uart.join(timeout=2.0)

        if proc.returncode != 0 or not ocm_dump.exists():
            print("XSDB STDOUT:\n", proc.stdout)
            print("XSDB STDERR:\n", proc.stderr)
            raise RuntimeError("XSDB execution failed")

        jtag_chain_txt = jtag_info.read_text(encoding="utf-8", errors="replace").strip() if jtag_info.exists() else ""
        uart_log = b"".join(uart_chunks).decode("utf-8", errors="replace")
        (EXPORT_DIR / "uart_com7_nearfield_live.log").write_text(uart_log, encoding="utf-8")
        (EXPORT_DIR / "jtag_chain_targets_live.log").write_text(jtag_chain_txt + "\n", encoding="utf-8")
        print("[FPGA-HIL-NF] Live JTAG Chain:\n" + jtag_chain_txt, flush=True)
        print("[FPGA-HIL-NF] Live COM7 UART Telemetry:\n" + uart_log.strip(), flush=True)

        words = [int(tok, 0) & 0xFFFFFFFF for tok in ocm_dump.read_text(encoding="utf-8").split()]
        magic      = words[0]
        hw_sig     = words[1]
        tot_w      = words[2]
        tot_err    = words[3]
        min_cyc    = words[4]
        max_cyc    = words[5]
        csu_idcode = words[6]
        csu_ver    = words[7]
        cnt_frq_hz = max(words[8], 1)
        e2e_ticks  = words[9]
        pmc_cycs   = words[10]
        stress_w   = words[11]
        stress_err = words[12]
        sil_crc32  = words[13]
        disp_ticks = words[14]

        if magic != 0x600DF00D:
            raise RuntimeError(f"Unexpected OCM magic 0x{magic:08X}")
        if sil_crc32 != exp_stress_crc32 or stress_err != 0:
            raise RuntimeError(f"Stress CRC/err mismatch: sil=0x{sil_crc32:08X} exp=0x{exp_stress_crc32:08X} err={stress_err}")

        iq_words = np.array(words[16 : 16 + 5120], dtype=np.uint32).reshape(80, 64)
        sil_wre = (iq_words & 0xFFFF).astype(np.uint16).view(np.int16)
        sil_wim = ((iq_words >> 16) & 0xFFFF).astype(np.uint16).view(np.int16)

        host_err = int(np.sum(sil_wre != gold_wre) + np.sum(sil_wim != gold_wim))
        np.savetxt(EXPORT_DIR / "fpga_silicon_wre_80x64.csv", sil_wre, fmt="%d", delimiter=",")
        np.savetxt(EXPORT_DIR / "fpga_silicon_wim_80x64.csv", sil_wim, fmt="%d", delimiter=",")

        viv = parse_vivado_reports(act_fclk_mhz)
        core_lat_us = round(float(max_cyc) / act_fclk_mhz, 4)
        disp_per_beam_us = round(((float(disp_ticks) * 1.0e6) / float(cnt_frq_hz)) / 80.0, 4)
        e2e_total_80_us = (float(e2e_ticks) * 1.0e6) / float(cnt_frq_hz)
        e2e_per_beam_us = round(e2e_total_80_us / 80.0, 4)

        summary = {
            **viv,
            "uart_port": COM_PORT,
            "uart_baud": BAUD_RATE,
            "zynqmp_csu_idcode": f"0x{csu_idcode:08X}",
            "zynqmp_csu_version": f"0x{csu_ver:08X}",
            "pl_hw_signature": f"0x{hw_sig:08X}",
            "ocm_completion_magic": f"0x{magic:08X}",
            "trajectory_beam_commands_on_silicon": 80,
            "stress_lfsr_beam_commands_on_silicon": 1000,
            "total_beam_commands_on_silicon": 1080,
            "columns_per_beam": 64,
            "trajectory_complex_weights_jtag_verified": int(tot_w),
            "stress_complex_weights_onchip_verified": int(stress_w),
            "total_complex_weights_verified_on_silicon": int(tot_w + stress_w),
            "onchip_trajectory_mismatches": int(tot_err),
            "jtag_readback_mismatches_vs_simulink": host_err,
            "stress_1000beam_mismatches": int(stress_err),
            "stress_64000weight_crc32_silicon": f"0x{sil_crc32:08X}",
            "stress_64000weight_crc32_host_golden": f"0x{exp_stress_crc32:08X}",
            "bit_exact_match_pct": 100.0 if (host_err == 0 and stress_err == 0) else 0.0,
            "internal_pl_core_cycles": int(max_cyc),
            "internal_pl_core_64col_latency_us": core_lat_us,
            "internal_pl_core_generation_rate_per_sec": int(round(1e6 / core_lat_us)),
            "cortex_a53_cntfrq_hz": int(cnt_frq_hz),
            "measured_ps_pl_axi_dispatch_compute_us": disp_per_beam_us,
            "measured_ps_pl_dispatch_updates_per_sec": int(round(1e6 / max(disp_per_beam_us, 1e-6))),
            "measured_e2e_axi_write_compute_64word_read_us": e2e_per_beam_us,
            "measured_e2e_ps_pl_beam_updates_per_sec": int(round(1e6 / max(e2e_per_beam_us, 1e-6))),
            "cortex_a53_pmu_cycles_per_e2e_beam": int(round(pmc_cycs / 80.0)),
            "elapsed_hil_sec": round(time.time() - t0, 2),
        }
        (EXPORT_DIR / "hardware_hil_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print("[FPGA-HIL-NF] LIVE SILICON SUMMARY:\n" + json.dumps(summary, indent=2), flush=True)
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
