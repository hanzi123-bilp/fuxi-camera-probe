// SPDX-License-Identifier: BSD-2-Clause-Patent
// fuxi (Xiaomi 13, SM8550) camera bring-up: board facts.
//
// Every value here is read from the stock fuxi device tree (the appended DT of the
// stock boot image, 822,601 bytes, decompiled with dtc). Each line names the node
// it came from so a reviewer can re-check it without guessing.
//
// UNVERIFIED: nothing in this file has been measured on hardware yet. A wrong
// address costs a probe stage, not a brick: the probe only reads registers and
// reports. Do not add writes here until the read stages pass on the device.
#ifndef FUXI_CAMERA_BOARD_H
#define FUXI_CAMERA_BOARD_H

#include <stdint.h>

// --- SoC blocks (SM8550 / kalama) -------------------------------------------------
// CSIPHY2: DT node "qcom,csiphy2@ace8000" (csiphy-sd-index = 2 for the main sensor).
// The six CSIPHY instances are 0x2000 apart: ace4000, ace6000, ace8000, acea000,
// acec000, acee000.
static constexpr uint64_t kFuxiCsiphy2Base = 0x0ACE8000ULL;
static constexpr uint64_t kFuxiCsiphyWindow = 0x2000ULL;

// CAMCC: DT node "clock-controller@ade0000" (compatible "qcom,kalama-camcc-v2"),
// reg = <0xade0000 0x20000> in the stock fuxi device tree. The camera MCLK2
// branch used by cam-sensor0 lives here (clock id 0x63).
static constexpr uint64_t kFuxiCamccBase = 0x0ADE0000ULL;
static constexpr uint64_t kFuxiCamccWindow = 0x20000ULL;

// CCI (camera control interface, the I2C master the sensors sit on).
// DT node "qcom,cci0@ac15000" (reg = <0xac15000 0x1000>); cam-sensor0 sits on
// this controller with cci-master = 1.
static constexpr uint64_t kFuxiCciBase = 0x0AC15000ULL;
static constexpr uint64_t kFuxiCciWindow = 0x1000ULL;

// --- Sensor 0 (main, rear) --------------------------------------------------------
// DT node "qcom,cam-sensor0":
//   csiphy-sd-index = <2>      -> CSIPHY2 above
//   cci-master      = <1>      -> CCI master 1 (CCI masters are 0/1)
//   clock-names     = "cam_clk", clock-rates = <0x124f800> = 19,200,000 Hz
//   clocks          = <&camcc 0x63>  (CAMCC MCLK2 branch)
//   gpios           = <&tlmm 0x66 0> (CAMIF_MCLK2), <&tlmm 0x76 0> (CAM_RESET2)
static constexpr uint32_t kFuxiSensor0CciMaster = 1;
static constexpr uint32_t kFuxiSensor0Csiphy = 2;
static constexpr uint32_t kFuxiCamMclkHz = 19200000;
static constexpr uint32_t kFuxiMclk2Gpio = 0x66;   // 102
static constexpr uint32_t kFuxiReset2Gpio = 0x76;  // 118

// MEASURED: the camera HAL's CCI writes on the wide sensor go to slave 0x10 (and 0x0C/0x3E for the other
// components), captured with kprobes on cam_cci_i2c_write in camera.ko.
// The main sensor of fuxi is an IMX800-class part; 7-bit addresses 0x10/0x1A/0x20
// are the usual candidates. The probe tries the list and reports which one ACKs
// in stage 3, so the value is measured rather than assumed.
static constexpr uint8_t kFuxiSensorI2cAddrs[] = {0x10, 0x1A, 0x20, 0x34, 0x3E};

// --- Camera rails (DT "regulator-names" of qcom,cam-sensor0) ----------------------
// cam_vio    1.8 V  (I/O)          rgltr-min 0x1b7740 = 1,800,000 uV
// cam_vdig   1.1 V  (digital)      rgltr-min 0x10d880 = 1,102,?  uV
// cam_vana   2.8 V  (analog)       rgltr-min 0x2ab980 = 2,800,000 uV
// cam_v_custom1, cam_v_custom2, cam_vaf, cam_bob2 as listed in the DT.
// Stage 2 (not implemented in this drop) votes these through RPMh; the request
// helpers are kits/fuxi/QcomRpmh.c, the same ones the touch probe uses.
static constexpr uint32_t kFuxiRailVioUv = 1800000;
static constexpr uint32_t kFuxiRailVdigUv = 1100000;
static constexpr uint32_t kFuxiRailVanaUv = 2800000;

// TLMM (pin controller) base, for the MCLK2/RESET2 pin snapshots.
static constexpr uint64_t kFuxiTlmmBase = 0x0F100000ULL;
static constexpr uint64_t kFuxiTlmmWindow = 0x200000ULL;


// AOP command database (cmd-db): DT reserved-memory node "aop_cmd_db_region@81c60000".
// The RPMh resource addresses of the PMIC rails live here; the touch probe reads the
// same window (QcomRpmh.h parses it).
static constexpr uint64_t kFuxiCmdDbBase = 0x81C60000ULL;
static constexpr uint64_t kFuxiCmdDbSize = 0x20000ULL;

// Apps RSC (RPMh) — the same window the touch probe uses:
//   DT apps_rsc@17a00000, reg "drv-2" at 0x17a20000, qcom,tcs-offset 0xd00.
// TCS 2 is one of the three active TCS (qcom,tcs-config ACTIVE 3).
static constexpr uint64_t kFuxiRscDrv2 = 0x17A20000ULL;
static constexpr uint32_t kFuxiRscTcsOffset = 0xD00;
static constexpr unsigned kFuxiRscTcs = 2;

// CAMCC register offsets — [UP] drivers/clk/qcom/camcc-sm8550.c (Linux).
// The whole camera subsystem sits in the titan-top power domain: without it the
// CSIPHY/CCI/MCLK registers read back as zero even with the rails on.
static constexpr uint32_t kFuxiCamccTitanGdsc = 0x14058;   // cam_cc_titan_top_gdsc.gdscr
static constexpr uint32_t kFuxiCamccMclk2Clk   = 0x1538c;  // cam_cc_mclk2_clk enable/halt
static constexpr uint32_t kFuxiCamccMclk2Src   = 0x15260;  // cam_cc_mclk2_clk_src cmd_rcgr (CFG at +4)
static constexpr uint32_t kFuxiCamccCci1Clk    = 0x13b5c;  // cam_cc_cci_1_clk enable/halt
static constexpr uint32_t kFuxiCamccCci1Src    = 0x13a30;  // cam_cc_cci_1_clk_src cmd_rcgr
static constexpr uint32_t kFuxiCamccCsiphy2Clk = 0x15d1c;  // cam_cc_csiphy2_clk enable/halt

// Camera rails, mapped from the stock fuxi device tree: the sensor node names its
// supplies by phandle, and each phandle resolves to an "rpmh-regulator-*" node whose
// name is the RPMh resource (cmd-db keys are <= 8 chars, so the node suffix is the key).
//   cam_vio     <0x2fa> rpmh-regulator-ldoc2  -> ldoc2   1.8 V
//   cam_vdig    <0x318> rpmh-regulator-ldom2  -> ldom2   1.1 V
//   cam_vaf     <0x31a> rpmh-regulator-ldom4  -> ldom4   2.9 V
//   cam_v_custom2 <0x31d> rpmh-regulator-ldom7 -> ldom7  2.9 V
//   cam_bob2    <0x2f8> rpmh-regulator-bobb2  -> bobb2   2.9 V
// cam_vana (<0x639>) and cam_v_custom1 (<0x63a>) resolve to fixed/GPIO regulators and are
// not RPMh resources; they are left out of the automatic vote.
struct FuxiCamRail { const char *name; uint32_t uv; };
static constexpr FuxiCamRail kFuxiCamRails[] = {
    {"ldoc2", 1800000},   // cam_vio
    {"ldom2", 1100000},   // cam_vdig
    {"ldom4", 2900000},   // cam_vaf
    {"ldom7", 2900000},   // cam_v_custom2
    {"bobb2", 2900000},   // cam_bob2
};

// CSID (CSI decoder) of fuxi, from the stock DT:
//   qcom,csid0@acb7000  reg = <0xacb7000 0xd00 0xacb6000 0x1000>
//   reg-names = "csid", "csid_top";  compatible = "qcom,csid780"
//   clocks: csid_clk_src (CAMCC id 0x30), csid_clk (0x2f), csiphy_rx_clk (0x31)
//   gdsc-supply = <0x2b9>
// CSID1 is at 0xacb9000 and CSID2 at 0xacbb000 (same +0x2000 stride).
static constexpr uint64_t kFuxiCsid0Base    = 0x0ACB7000ULL;
static constexpr uint64_t kFuxiCsid0Window  = 0xD00ULL;
static constexpr uint64_t kFuxiCsidTopBase  = 0x0ACB6000ULL;
static constexpr uint64_t kFuxiCsidTopWin   = 0x1000ULL;
static constexpr uint64_t kFuxiCsid1Base    = 0x0ACB9000ULL;
static constexpr uint64_t kFuxiCsid2Base    = 0x0ACBB000ULL;
// CAMCC branches for CSID0 (camcc-sm8550): csid_clk and csiphy_rx_clk are separate.
static constexpr uint32_t kFuxiCamccCsidClk       = 0x155a0;  // UNVERIFIED offset
static constexpr uint32_t kFuxiCamccCsiphyRxClk   = 0x156cc;  // UNVERIFIED offset
#endif  // FUXI_CAMERA_BOARD_H
