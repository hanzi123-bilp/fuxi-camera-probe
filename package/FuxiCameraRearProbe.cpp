// SPDX-License-Identifier: BSD-2-Clause-Patent
// fuxi (Xiaomi 13, SM8550) camera bring-up probe v4.
//
// Register values marked [UP] come from the upstream Linux drivers:
//   drivers/clk/qcom/camcc-sm8550.c      CAMCC block (base 0x0ADE0000, DT clock-controller@ade0000)
//   drivers/i2c/busses/i2c-qcom-cci.c    CCI block (base 0x0AC15000, DT qcom,cci0@ac15000)
// Values marked [DT] come from the stock fuxi device tree.
//
// Stages (`fuxi-camera=<n>`):
//   1  read CSIPHY2 / CAMCC / CCI identity + status                       read only
//   2  read the MCLK2 / RESET2 TLMM configuration                         read only
//   3  read the AOP command database, list the rail names                 read only
//   4  vote one rail through RPMh (operator picks the name)               RPMh write
//   5  camera subsystem on: titan GDSC, MCLK2 19.2 MHz, CCI_1 clock,      CAMCC + TLMM writes
//      RESET2 released
//   6  CCI reset + timing + read the sensor chip id                       CCI writes
//
// Stages 5 and 6 also require `fuxi-camera-write=1`: they change clock and GPIO
// state. Stages 1-3 are read only and safe on any unit.
//
// `fuxi-camera-panic=1` panics at the end (or at the first failure) with the four
// rows, so the result is readable without a display driver.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <string.h>
#include <libkern/libkern.h>
#include <kern/debug.h>
#include <pexpert/pexpert.h>

extern "C" {
#include "QcomRpmh.h"
}

#include "FuxiCameraBoard.h"
#include "FuxiImx800Init.h"
#include "FuxiCsiphySm8550.h"

extern "C" {
char native_camera_rows[4][120];
volatile uint32_t native_camera_stage_req;
volatile uint32_t native_camera_stage_done;
volatile int native_camera_error;
volatile uint32_t native_camera_regs[8];
volatile uint32_t native_camera_rails;
char native_camera_rail_names[64];
char native_camera_rail_vote[32];
volatile uint32_t native_camera_sensor_id;
volatile uint32_t native_camera_sensor_addr;
}

namespace {

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t length, Region &region)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}

uint32_t rd32(uintptr_t base, uint32_t off)
{
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}

void wr32(uintptr_t base, uint32_t off, uint32_t value)
{
    *reinterpret_cast<volatile uint32_t *>(base + off) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

void setRow(int index, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vsnprintf(native_camera_rows[index], sizeof(native_camera_rows[index]), fmt, args);
    va_end(args);
}

unsigned scanRailNames(const uint8_t *db, size_t bytes, char *out, size_t outBytes)
{
    const char *prefixes[] = {"ldo", "ldob", "smps", "bob", "smp"};
    size_t used = 0;
    unsigned found = 0;
    out[0] = '\0';
    for (size_t i = 0; i + 4 < bytes && found < 12; i++) {
        bool printable = true;
        size_t len = 0;
        while (len < 8 && i + len < bytes) {
            const char c = static_cast<char>(db[i + len]);
            if (c == '\0') break;
            if ((c < 'a' || c > 'z') && (c < '0' || c > '9')) { printable = false; break; }
            len++;
        }
        if (!printable || len < 3 || len == 8) continue;
        if (i + len < bytes && db[i + len] != '\0') continue;
        bool match = false;
        for (const char *p : prefixes) {
            const size_t plen = strlen(p);
            if (len >= plen && strncmp(reinterpret_cast<const char *>(db + i), p, plen) == 0) { match = true; break; }
        }
        if (!match) continue;
        if (used + len + 2 >= outBytes) break;
        memcpy(out + used, db + i, len);
        used += len;
        out[used++] = ' ';
        out[used] = '\0';
        found++;
        i += len;
    }
    native_camera_rails = found;
    return found;
}

int rpmhSend(Region &rsc, const QcomRscLayout &layout, unsigned tcs,
             const uint32_t *addresses, const uint32_t *values, unsigned count)
{
    QcomRpmhWrite writes[24];
    const uint32_t base = layout.tcs_stride * tcs;
    unsigned i = 0;
    for (; i < 1000 && rd32(rsc.va, kFuxiRscTcsOffset + base + layout.status) == 0; ++i) IODelay(10);
    if (i == 1000) return -16;
    const unsigned n = qcom_rpmh_active_request(&layout, tcs, addresses, values, count, writes, 24);
    if (!n) return -22;
    for (unsigned k = 0; k < n; ++k) wr32(rsc.va, kFuxiRscTcsOffset + writes[k].offset, writes[k].value);
    for (i = 0; i < 1000 && !(rd32(rsc.va, kFuxiRscTcsOffset + layout.irq_status) & (1u << tcs)); ++i) IODelay(10);
    if (i == 1000) return -14;
    const unsigned m = qcom_rpmh_finish(&layout, tcs, writes, 24);
    for (unsigned k = 0; k < m; ++k) wr32(rsc.va, kFuxiRscTcsOffset + writes[k].offset, writes[k].value);
    return 0;
}

// ---- CAMCC ----------------------------------------------------------------
// GDSC and branch bits follow the upstream camcc-sm8550 driver and the qcom
// clock framework: a GDSC powers on when its bit 0 (SW_COLLAPSE) is cleared and
// reports state in bit 31 (PWR_ON); a branch clock is on when bit 0 of its CBCR
// is set and bit 31 (CLK_OFF) reads back clear.
bool gdscOn(Region &camcc, uint32_t offset, uint32_t *last)
{
    uint32_t v = rd32(camcc.va, offset);
    if (last) *last = v;
    wr32(camcc.va, offset, v & ~1u);
    for (unsigned i = 0; i < 200; ++i) {
        v = rd32(camcc.va, offset);
        if (last) *last = v;
        if (v & (1u << 31)) return true;
        IODelay(10);
    }
    return false;
}

bool branchOn(Region &camcc, uint32_t offset, uint32_t *last)
{
    uint32_t v = rd32(camcc.va, offset);
    wr32(camcc.va, offset, v | 1u);
    for (unsigned i = 0; i < 200; ++i) {
        v = rd32(camcc.va, offset);
        if (last) *last = v;
        if (!(v & (1u << 31))) return true;
        IODelay(10);
    }
    return false;
}

// Select a RCG2 source: SRC_SEL lives in bits 10:8 of CFG_RCGR (cmd_rcgr + 4),
// the update is triggered by bit 0 of CMD_RCGR (cmd_rcgr). [UP] clk-rcg2.c
bool rcgSelectSource(Region &camcc, uint32_t cmdRcgr, uint32_t srcSel, uint32_t *last)
{
    uint32_t cfg = rd32(camcc.va, cmdRcgr + 4);
    cfg &= ~(7u << 8);
    cfg |= (srcSel & 7u) << 8;
    wr32(camcc.va, cmdRcgr + 4, cfg);
    wr32(camcc.va, cmdRcgr, rd32(camcc.va, cmdRcgr) | 1u);
    IODelay(50);
    if (last) *last = rd32(camcc.va, cmdRcgr + 4);
    return true;
}

// ---- CCI ------------------------------------------------------------------
// i2c-qcom-cci.c protocol: load a command into the queue's LOAD_DATA register,
// then run the queue by copying CUR_WORD_CNT into EXEC_WORD_CNT and setting the
// queue's bit in CCI_QUEUE_START; completion is the queue's REPORT bit in
// CCI_IRQ_STATUS_0.
constexpr uint32_t kCciReset = 0x004, kCciQueueStart = 0x008;
constexpr uint32_t kCciIrqGlobalClear = 0xc00, kCciIrqMask0 = 0xc04;
constexpr uint32_t kCciIrqClear0 = 0xc08, kCciIrqStatus0 = 0xc0c;
constexpr uint32_t kCciSetParam = 1, kCciRead = 10;

uint32_t cciRegReadData(unsigned m) { return 0x118 + 0x100 * m; }
uint32_t cciRegReadLevel(unsigned m) { return 0x11c + 0x100 * m; }
uint32_t cciQueueReg(unsigned m, unsigned q, uint32_t base) { return base + 0x200 * m + 0x100 * q; }

bool cciWaitReport(Region &cci, unsigned m, unsigned q)
{
    const uint32_t bit = 1u << (m * 2 + q) << 12;   // RD_DONE/REPORT bits sit at 12 + 2m + q
    for (unsigned i = 0; i < 500; ++i) {
        const uint32_t st = rd32(cci.va, kCciIrqStatus0);
        if (st & bit) {
            wr32(cci.va, kCciIrqClear0, st);
            wr32(cci.va, kCciIrqGlobalClear, 1);
            return true;
        }
        if (st & (1u << 27 | 1u << 28 | 1u << 29 | 1u << 30)) {   // NACK
            wr32(cci.va, kCciIrqClear0, st);
            wr32(cci.va, kCciIrqGlobalClear, 1);
            return false;
        }
        IODelay(10);
    }
    return false;
}

bool cciReadReg(Region &cci, unsigned master, uint8_t addr, uint16_t reg, uint8_t *out, unsigned len)
{
    const unsigned q = 1;   // reads use queue 1 [UP]
    const uint32_t load = cciQueueReg(master, q, 0x310);
    wr32(cci.va, load, kCciSetParam | ((addr & 0x7f) << 4));
    wr32(cci.va, load, (len << 4) | kCciRead);
    const uint32_t cur = cciQueueReg(master, q, 0x304);
    const uint32_t exec = cciQueueReg(master, q, 0x300);
    wr32(cci.va, exec, rd32(cci.va, cur));
    wr32(cci.va, kCciQueueStart, 1u << (master * 2 + q));
    if (!cciWaitReport(cci, master, q)) return false;
    const uint32_t words = rd32(cci.va, cciRegReadLevel(master));
    unsigned index = 0;
    for (uint32_t w = 0; w < words && index < len; ++w) {
        const uint32_t v = rd32(cci.va, cciRegReadData(master));
        for (unsigned i = 0; i < 4 && index < len; ++i) {
            if (w == 0 && i == 0) continue;   // first byte is the address echo [UP]
            out[index++] = static_cast<uint8_t>((v >> (i * 8)) & 0xff);
        }
    }
    return true;
}

// One 3-byte write (16-bit register, 8-bit value) through CCI queue 0, as
// i2c-qcom-cci.c cci_i2c_write does: SET_PARAM, one payload word, REPORT.
bool cciWriteReg(Region &cci, unsigned master, uint8_t addr, uint16_t reg, uint8_t val)
{
    const unsigned q = 0;                                  // writes use queue 0
    const uint32_t load = cciQueueReg(master, q, 0x310);
    wr32(cci.va, load, kCciSetParam | ((addr & 0x7f) << 4));
    const uint32_t payload = 0x39u | ((uint32_t)(reg >> 8) << 8) |
                             ((uint32_t)(reg & 0xff) << 16) | ((uint32_t)val << 24);
    wr32(cci.va, load, payload);
    wr32(cci.va, load, 0x108u);                            // REPORT | IRQ_EN
    const uint32_t cur = cciQueueReg(master, q, 0x304);
    const uint32_t exec = cciQueueReg(master, q, 0x300);
    wr32(cci.va, exec, rd32(cci.va, cur));
    wr32(cci.va, kCciQueueStart, 1u << (master * 2 + q));
    return cciWaitReport(cci, master, q);
}
bool cciInit(Region &cci, unsigned master)
{
    // Reset the whole controller and wait for RST_DONE_ACK (bit 24).
    wr32(cci.va, kCciReset, 0x0f73f3f7u);
    bool done = false;
    for (unsigned i = 0; i < 500; ++i) {
        const uint32_t st = rd32(cci.va, kCciIrqStatus0);
        if (st & (1u << 24)) { wr32(cci.va, kCciIrqClear0, st); done = true; break; }
        IODelay(10);
    }
    if (!done) return false;
    // Timings for 19.2 MHz, standard mode (i2c-qcom-cci.c cci_hw_params[0][0]).
    wr32(cci.va, 0x100 + 0x100 * master, (78u << 16) | 114u);
    wr32(cci.va, 0x104 + 0x100 * master, (28u << 16) | 28u);
    wr32(cci.va, 0x108 + 0x100 * master, (10u << 16) | 77u);
    wr32(cci.va, 0x10c + 0x100 * master, 118u);
    wr32(cci.va, 0x110 + 0x100 * master, (1u << 8) | (6u << 4) | 1u);
    wr32(cci.va, kCciIrqMask0, 0x0718ce73u);   // RD_DONE/REPORT/RST/HALT + errors [UP]
    return true;
}

}  // namespace

extern "C" int native_camera_probe(void)
{
    int requested = 0;
    if (PE_parse_boot_argn("fuxi-camera", &requested, sizeof(requested)) == false) return 0;
    if (requested <= 0) return 0;
    native_camera_stage_req = static_cast<uint32_t>(requested);

    /* One boot argument is enough for a test image (kernel_args has a 1000-byte budget):
     * fuxi-camera=<stage> allows the writes from stage 5 up and leaves the four rows on the panic
     * screen. fuxi-camera-write=0 / fuxi-camera-panic=0 turn either off for a read-only run. */
    int panic_at_end = 1, allow_write = requested >= 5 ? 1 : 0;
    (void)PE_parse_boot_argn("fuxi-camera-panic", &panic_at_end, sizeof(panic_at_end));
    (void)PE_parse_boot_argn("fuxi-camera-write", &allow_write, sizeof(allow_write));

    Region csiphy, camcc, cci, tlmm;
    uint8_t *db = nullptr;   // cmd-db copy, allocated in stage 3 (keeps the kernel __DATA small)
    bool have_db = false;

    // ---- diagnostic sub-stages for the stage-1 reads (fuxi-camera=20..30) -------
    // Each value runs exactly one step and then panics with the rows, so the boot
    // argument itself identifies which step hit the platform error.
    if (requested >= 20) {
        if (requested == 20) {
            setRow(0, "20 noop");
        } else if (requested == 21) {
            setRow(0, "21 map phy2 %s", mapRegion(kFuxiCsiphy2Base, kFuxiCsiphyWindow, csiphy) ? "ok" : "FAIL");
        } else if (requested == 22) {
            setRow(0, "22 map cc %s", mapRegion(kFuxiCamccBase, kFuxiCamccWindow, camcc) ? "ok" : "FAIL");
        } else if (requested == 23) {
            setRow(0, "23 map cci %s", mapRegion(kFuxiCciBase, kFuxiCciWindow, cci) ? "ok" : "FAIL");
        } else if (requested == 24) {
            const bool a = mapRegion(kFuxiCsiphy2Base, kFuxiCsiphyWindow, csiphy);
            const bool b = mapRegion(kFuxiCamccBase, kFuxiCamccWindow, camcc);
            const bool d = mapRegion(kFuxiCciBase, kFuxiCciWindow, cci);
            setRow(0, "24 map phy2=%d cc=%d cci=%d", a, b, d);
        } else if (requested == 25) {
            const bool a = mapRegion(kFuxiCsiphy2Base, kFuxiCsiphyWindow, csiphy);
            setRow(0, "25 map phy2=%d", a);
            if (a) setRow(1, "25 phy2[0]=%08x", rd32(csiphy.va, 0x000));
        } else if (requested == 26) {
            const bool a = mapRegion(kFuxiCsiphy2Base, kFuxiCsiphyWindow, csiphy);
            setRow(0, "26 map phy2=%d", a);
            if (a) setRow(1, "26 phy2[0]=%08x phy2[4]=%08x", rd32(csiphy.va, 0x000), rd32(csiphy.va, 0x004));
        } else if (requested == 27) {
            const bool b = mapRegion(kFuxiCamccBase, kFuxiCamccWindow, camcc);
            setRow(0, "27 map cc=%d", b);
            if (b) setRow(1, "27 cc[0]=%08x", rd32(camcc.va, 0x000));
        } else if (requested == 28) {
            const bool d = mapRegion(kFuxiCciBase, kFuxiCciWindow, cci);
            setRow(0, "28 map cci=%d", d);
            if (d) setRow(1, "28 cci_irq=%08x", rd32(cci.va, kCciIrqStatus0));
        } else if (requested == 29) {
            setRow(0, "29 map tlmm %s", mapRegion(kFuxiTlmmBase, kFuxiTlmmWindow, tlmm) ? "ok" : "FAIL");
        } else if (requested == 30) {
            const bool a = mapRegion(kFuxiTlmmBase, kFuxiTlmmWindow, tlmm);
            setRow(0, "30 map tlmm=%d", a);
            if (a) setRow(1, "30 mclk2=%08x rst2=%08x", rd32(tlmm.va, 0x1000u * kFuxiMclk2Gpio), rd32(tlmm.va, 0x1000u * kFuxiReset2Gpio));
        }
        setRow(3, "sub %d done", requested);
        goto done;
    }

    // ---- stage 1 ---------------------------------------------------------------
    if (!mapRegion(kFuxiCsiphy2Base, kFuxiCsiphyWindow, csiphy) ||
        !mapRegion(kFuxiCamccBase, kFuxiCamccWindow, camcc) ||
        !mapRegion(kFuxiCciBase, kFuxiCciWindow, cci)) {
        setRow(3, "s1 FAIL map phy2/cc/cci");
        native_camera_error = 1;
        goto done;
    }
    native_camera_regs[0] = rd32(csiphy.va, 0x000);
    native_camera_regs[1] = rd32(csiphy.va, 0x004);
    native_camera_regs[2] = rd32(camcc.va, 0x000);
    native_camera_regs[3] = rd32(cci.va, kCciIrqStatus0);
    setRow(0, "s1 phy2=%08x cc=%08x cci_irq=%08x",
           native_camera_regs[0], native_camera_regs[2], native_camera_regs[3]);
    native_camera_stage_done = 1;

    // ---- stage 2: pins ---------------------------------------------------------
    if (requested >= 2) {
        if (!mapRegion(kFuxiTlmmBase, kFuxiTlmmWindow, tlmm)) {
            setRow(3, "s2 FAIL map TLMM");
            native_camera_error = 2;
            goto done;
        }
        setRow(1, "s2 mclk2=%08x rst2=%08x",
               rd32(tlmm.va, 0x1000u * kFuxiMclk2Gpio), rd32(tlmm.va, 0x1000u * kFuxiReset2Gpio));
        native_camera_stage_done = 2;
    }

    // ---- stage 3: cmd-db -------------------------------------------------------
    if (requested >= 3) {
        Region dbw;
        if (!mapRegion(kFuxiCmdDbBase, kFuxiCmdDbSize, dbw)) {
            setRow(3, "s3 FAIL map cmd-db");
            native_camera_error = 3;
            goto done;
        }
        db = static_cast<uint8_t *>(IOMalloc(kFuxiCmdDbSize));
        if (!db) {
            setRow(3, "s3 FAIL alloc cmd-db");
            native_camera_error = 3;
            goto done;
        }
        for (size_t i = 0; i < kFuxiCmdDbSize; i += 4) {
            const uint32_t w = rd32(dbw.va, static_cast<uint32_t>(i));
            memcpy(db + i, &w, 4);
        }
        have_db = true;
        const unsigned rails = scanRailNames(db, kFuxiCmdDbSize, native_camera_rail_names, sizeof native_camera_rail_names);
        setRow(2, "s3 rails(%u): %.40s", rails, native_camera_rail_names);
        native_camera_stage_done = 3;
    }

    // ---- stage 4: rail vote (single rail, or "auto" = the whole camera set) -----
    if (requested >= 4) {
        char spec[32] = {0};
        if (PE_parse_boot_argn("fuxi-camera-rail", spec, sizeof spec) == false || spec[0] == '\0') {
            snprintf(spec, sizeof spec, "auto");
        }
        if (!have_db) {
            setRow(2, "s4 needs stage 3 first");
        } else {
            Region rsc;
            QcomRscLayout layout = {};
            bool rscOk = mapRegion(kFuxiRscDrv2, 0x10000, rsc);
            if (rscOk) layout = qcom_rsc_layout(rd32(rsc.va, 0));
            // Vote one resource by cmd-db name. Returns 0 or a negative RPMh error.
            auto voteOne = [&](const char *name, uint32_t uv, uint32_t *idxOut) -> int {
                if (!rscOk) return -1;
                QcomRpmhResource res;
                const int found = qcom_cmd_db_find(db, kFuxiCmdDbSize, name, &res);
                if (found != QcomRpmhOk) return found;
                uint32_t index = 0;
                if (qcom_rpmh_level_index(&res, uv, &index) != QcomRpmhOk) return -2;
                if (idxOut) *idxOut = index;
                const uint32_t addr = res.address, val = index;
                return rpmhSend(rsc, layout, kFuxiRscTcs, &addr, &val, 1);
            };
            if (strcmp(spec, "auto") == 0) {
                unsigned ok = 0, tried = 0;
                int lastRc = 0;
                char detail[64] = {0};
                for (unsigned i = 0; i < sizeof kFuxiCamRails / sizeof kFuxiCamRails[0]; ++i) {
                    uint32_t idx = 0;
                    const int rc = voteOne(kFuxiCamRails[i].name, kFuxiCamRails[i].uv, &idx);
                    tried++;
                    if (rc == 0) ok++;
                    else if (!lastRc) lastRc = rc;
                    if (i < 3) {
                        char one[20];
                        snprintf(one, sizeof one, "%s=%d ", kFuxiCamRails[i].name, rc);
                        strncat(detail, one, sizeof detail - strlen(detail) - 1);
                    }
                }
                snprintf(native_camera_rail_vote, sizeof native_camera_rail_vote,
                         "auto ok=%u/%u last=%d", ok, tried, lastRc);
                setRow(2, "s4 %s %s", native_camera_rail_vote, detail);
                if (lastRc) native_camera_error = 7;
            } else {
                char *at = strchr(spec, '@');
                uint32_t uv = 0;
                if (at) { *at = '\0'; for (char *q = at + 1; *q >= '0' && *q <= '9'; q++) uv = uv * 10 + (*q - '0'); }
                if (strcmp(spec, "off") == 0) uv = 0;
                uint32_t idx = 0;
                const int rc = voteOne(spec, uv, &idx);
                snprintf(native_camera_rail_vote, sizeof native_camera_rail_vote,
                         "%s@%u idx=%u rc=%d", spec, uv, idx, rc);
                setRow(2, "s4 %s", native_camera_rail_vote);
                if (rc) native_camera_error = 7;
            }
        }
        native_camera_stage_done = 4;
    }
    // ---- stage 5: camera subsystem on ----------------------------------------
    if (requested >= 5) {
        if (!allow_write) {
            setRow(2, "s5 needs fuxi-camera-write=1");
        } else {
            uint32_t gdsc = 0, mclk = 0, cciClk = 0;
            const bool gdscOk = gdscOn(camcc, kFuxiCamccTitanGdsc, &gdsc);
            const bool mclkOk = branchOn(camcc, kFuxiCamccMclk2Clk, &mclk);
            const bool cciOk = branchOn(camcc, kFuxiCamccCci1Clk, &cciClk);
            rcgSelectSource(camcc, kFuxiCamccMclk2Src, 0, nullptr);   // parent 0 = BI_TCXO 19.2 MHz [UP]
            // RESET2 (GPIO 118): function 0, output enabled, driven high.
            wr32(tlmm.va, 0x1000u * kFuxiReset2Gpio, (1u << 9) | (3u << 6) | 3u);
            wr32(tlmm.va, 0x1000u * kFuxiReset2Gpio + 4, 1u << 1);
            setRow(2, "s5 gdsc=%d/%08x mclk=%d/%08x cci=%d/%08x",
                   gdscOk, gdsc, mclkOk, mclk, cciOk, cciClk);
            if (!gdscOk || !mclkOk || !cciOk) native_camera_error = 8;
        }
        native_camera_stage_done = 5;
    }

    // ---- stage 10: CSID0 snapshot ---------------------------------------------
    // fuxi's decoder is "qcom,csid780" at 0xacb7000 with its wrapper at 0xacb6000.
    // Mainline only carries the 680 and the generic gen3 ops, so this stage reads
    // what the block reports instead of programming it: the version words tell us
    // whether the decoder is powered and which register map applies.
    if (requested >= 10) {
        Region csid, csidTop;
        if (!mapRegion(kFuxiCsid0Base, kFuxiCsid0Window, csid)) {
            setRow(2, "s10 FAIL map CSID0 @%llx", kFuxiCsid0Base);
            native_camera_error = 13;
        } else {
            const uint32_t ver = rd32(csid.va, 0x0000);
            const uint32_t st  = rd32(csid.va, 0x0004);
            uint32_t top = 0;
            if (mapRegion(kFuxiCsidTopBase, kFuxiCsidTopWin, csidTop)) top = rd32(csidTop.va, 0x0000);
            setRow(2, "s10 csid0 ver=%08x st=%08x top=%08x", ver, st, top);
            native_camera_stage_done = 10;
        }
    }
    // ---- stage 9: CSIPHY2 lane table (SM8550 v2.1.2) ---------------------------
    // The mainline camss table for this exact PHY. mask==0 writes the value,
    // otherwise it is a read-modify-write of the masked bits.
    if (requested >= 9) {
        if (!allow_write) {
            setRow(2, "s9 needs fuxi-camera-write=1");
        } else {
            unsigned written = 0;
            for (unsigned i = 0; i < kFuxiCsiphySm8550Count; ++i) {
                const FuxiCsiphyReg &r = kFuxiCsiphySm8550[i];
                if (r.mask == 0) {
                    wr32(csiphy.va, r.off, r.val);
                } else {
                    uint32_t v = rd32(csiphy.va, r.off);
                    v &= ~(uint32_t)r.mask;
                    v |= (uint32_t)r.val & r.mask;
                    wr32(csiphy.va, r.off, v);
                }
                written++;
            }
            IODelay(100);
            setRow(2, "s9 phy lanes %u/%u written %08x/%08x",
                   written, kFuxiCsiphySm8550Count,
                   rd32(csiphy.va, 0x0000), rd32(csiphy.va, 0x0e00));
            native_camera_stage_done = 9;
        }
        if (requested >= 9 && !allow_write) native_camera_stage_done = 9;
    }
    // ---- stage 8: CSIPHY2 clock + status snapshot ------------------------------
    // The SM8550 CSIPHY is the v2.1.2 block: its lane programming differs from the
    // v1.2.1 tables used on sc7280, so this stage only brings the PHY clock up and
    // reports what the block says about itself. Writing the lane sequence without a
    // v2.1.2 reference would be guesswork; the snapshot below is the input needed to
    // pick the right one.
    if (requested >= 8) {
        uint32_t clk = 0;
        const bool ok = branchOn(camcc, kFuxiCamccCsiphy2Clk, &clk);
        const uint32_t ver = rd32(csiphy.va, 0x000);
        const uint32_t irq = rd32(csiphy.va, 0x004);
        const uint32_t st1 = rd32(csiphy.va, 0x010);
        const uint32_t st2 = rd32(csiphy.va, 0x020);
        setRow(2, "s8 phy2clk=%d/%08x ver=%08x irq=%08x %08x/%08x",
               ok, clk, ver, irq, st1, st2);
        if (!ok) native_camera_error = 12;
        native_camera_stage_done = 8;
    }
    // ---- stage 7: IMX800 init table over CCI ---------------------------------
    if (requested >= 7) {
        if (!allow_write) {
            setRow(2, "s7 needs fuxi-camera-write=1");
        } else if (!cciInit(cci, kFuxiSensor0CciMaster)) {
            setRow(2, "s7 cci reset timeout");
            native_camera_error = 9;
        } else {
            unsigned ok = 0, tried = 0;
            for (unsigned i = 0; i < kFuxiImx800InitCount; ++i) {
                tried++;
                if (cciWriteReg(cci, kFuxiSensor0CciMaster, 0x10,
                                kFuxiImx800Init[i].reg, kFuxiImx800Init[i].val)) ok++;
                else break;                                // stop at the first NAK
            }
            setRow(2, "s7 init %u/%u written", ok, tried);
            if (ok != kFuxiImx800InitCount) native_camera_error = 11;
        }
        native_camera_stage_done = 7;
    }
    // ---- stage 6: sensor chip id over CCI ------------------------------------
    if (requested >= 6) {
        if (!allow_write) {
            setRow(2, "s6 needs fuxi-camera-write=1");
        } else if (!cciInit(cci, kFuxiSensor0CciMaster)) {
            setRow(2, "s6 cci reset timeout");
            native_camera_error = 9;
        } else {
            native_camera_sensor_id = 0;
            native_camera_sensor_addr = 0;
            for (unsigned i = 0; i < sizeof kFuxiSensorI2cAddrs; ++i) {
                uint8_t b[4] = {0, 0, 0, 0};
                if (!cciReadReg(cci, kFuxiSensor0CciMaster, kFuxiSensorI2cAddrs[i], 0x0000, b, 4)) continue;
                const uint32_t id = (uint32_t)b[0] << 8 | b[1];
                native_camera_sensor_addr = kFuxiSensorI2cAddrs[i];
                native_camera_sensor_id = id;
                if (id != 0 && id != 0xffff) break;
            }
            setRow(2, "s6 sensor addr=%02x id=%04x", native_camera_sensor_addr, native_camera_sensor_id);
            if (!native_camera_sensor_id || native_camera_sensor_id == 0xffff) native_camera_error = 10;
        }
        native_camera_stage_done = 6;
    }

done:
    if (native_camera_rows[3][0] == '\0') {
        setRow(3, "cam done stage=%u err=%d", native_camera_stage_done, native_camera_error);
    }
    for (int i = 0; i < 4; i++) printf("FUXI-CAM %s\n", native_camera_rows[i]);
    if (panic_at_end) {
        panic("fuxi-camera: %s | %s | %s | %s",
              native_camera_rows[0], native_camera_rows[1],
              native_camera_rows[2], native_camera_rows[3]);
    }
    if (db) IOFree(db, kFuxiCmdDbSize);
    return native_camera_error;
}
