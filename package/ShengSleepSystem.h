// SPDX-License-Identifier: BSD-2-Clause-Patent
// System-level platform sleep for sheng (HANDOFF TODO-3.1, second stage; kern.unixnu_sleep_system, default 0). ArmCpu's deep wait
// (kern.unixnu_sleep_psci) asks PSCI for a power state; for the system-level one (0x4100c344, kalama.dtsi cluster-e3) to let the SoC's
// rails and XO go, the application processor's RSC must hold sleep and wake sets for the votes it keeps while awake, and the wake
// sources that the GIC can no longer see must reach the always-on PDC. Bits of the control:
// - SHENG_SLEEP_SYS_RPMH: the sleep set drops the apps memory votes (DDR/LLCC BCMs from CpuFreqProbe) and VideoProbe's coupled
//   mxc.lvl vote to 0, the wake set puts back what was voted when the sleep began. Written into TCS 3..4 (sleep) and 5..6 (wake)
//   of DRV2 before the wait, emptied after it (sm8550.dtsi apps_rsc: qcom,tcs-config ACTIVE 3, SLEEP 2, WAKE 2, CONTROL 0; TCS 0..2
//   stay with the drivers). Keeping mxc.lvl dropped with the memory BCMs is required for 0x4100c344 (cd88cg6 hardware isolation:
//   dropping only SH0/MC0/ACV without mxc.lvl hardware-reset to fastboot even with Wi-Fi untouched).
// - SHENG_SLEEP_SYS_PDC_LID: the lid (TLMM GPIO 171) through PDC pin 120 to SPI 635, level high (open), armed only when the lid was
//   closed as the sleep began. The power key's SPMI line is PDC pin 1 already (SPI 481). The SPI is masked while awake (see
//   sheng_pdc_lid_window).
// - SHENG_SLEEP_SYS_XO: the sleep set also drops QcomDwc3's xo.lvl vote (3) to 0; only with SHENG_SLEEP_SYS_RPMH.
// - SHENG_SLEEP_SYS_MMCX: the sleep set also drops VideoProbe's mmcx.lvl vote; only with SHENG_SLEEP_SYS_RPMH.
//   Kept separate from SHENG_SLEEP_SYS_RPMH because DISP_CC_MDSS_CORE_GDSC shares MMCX while disp-standby=3 keeps MDSS powered.
// - SHENG_SLEEP_SYS_MM1: the sleep set also drops VideoProbe's MM1 (bcm_mm1) vote; only with SHENG_SLEEP_SYS_RPMH.
//   Split from SHENG_SLEEP_SYS_MMCX so hardware can test keeping mmcx.lvl alive with or without MM1 (e.g. control=3 vs 19 vs 27).
// Values from ianchb/sm8550-mainline @ 42f3b40c: rpmh-rsc.c, rpmh.c, bcm-voter.c, include/soc/qcom/tcs.h, qcom-pdc.c,
// pinctrl-sm8550.c, sm8550.dtsi. Pure C, host-tested by tests/sheng_sleep_system_host.c.
#ifndef SHENG_SLEEP_SYSTEM_H
#define SHENG_SLEEP_SYSTEM_H
#include <stdint.h>
#include "QcomRpmh.h"
#ifdef __cplusplus
extern "C" {
#endif

#define SHENG_SLEEP_SYS_RPMH 1u
#define SHENG_SLEEP_SYS_PDC_LID 2u
#define SHENG_SLEEP_SYS_XO 4u
#define SHENG_SLEEP_SYS_MMCX 8u
#define SHENG_SLEEP_SYS_MM1 16u
#define SHENG_SLEEP_SYS_ALL 31u

static inline int sheng_sleep_system_valid(int value)
{
    if (value < 0 || (unsigned)value > SHENG_SLEEP_SYS_ALL) return 0;
    return !((unsigned)value & (SHENG_SLEEP_SYS_XO | SHENG_SLEEP_SYS_MMCX | SHENG_SLEEP_SYS_MM1)) ||
           ((unsigned)value & SHENG_SLEEP_SYS_RPMH);
}

static inline int sheng_sleep_system_want_mmcx(uint32_t control)
{
    return (control & SHENG_SLEEP_SYS_RPMH) && (control & SHENG_SLEEP_SYS_MMCX);
}

static inline int sheng_sleep_system_want_mm1(uint32_t control)
{
    return (control & SHENG_SLEEP_SYS_RPMH) && (control & SHENG_SLEEP_SYS_MM1);
}

// ---- RPMh sleep and wake sets ----
#define SHENG_RSC_SLEEP_TCS 3u
#define SHENG_RSC_WAKE_TCS 5u
#define SHENG_RSC_SET_TCS 2u      // TCSes per set
#define SHENG_RSC_SET_CMDS 4u     // commands this code puts in one TCS (as qcom_rpmh_active_request)
#define SHENG_SLEEP_VOTES_MAX (SHENG_RSC_SET_TCS * SHENG_RSC_SET_CMDS)

// One apps vote: for an ARC (bcm 0) wake_x is the level index; for a BCM, vote_x and vote_y and the VCD (cmd-db aux data). The sleep
// value is always 0: the point of the sleep set is to let go.
typedef struct {
    uint32_t address, wake_x, wake_y;
    uint8_t bcm, vcd;
} ShengRpmhVote;

// bcm-voter.c tcs_list_gen: the last BCM of a run of the same VCD carries the commit bit.
static inline int sheng_rpmh_bcm_commit(const ShengRpmhVote *v, unsigned count, unsigned i)
{
    if (!v[i].bcm) return 0;
    return i + 1 == count || !v[i + 1].bcm || v[i + 1].vcd != v[i].vcd;
}

// tcs.h BCM_TCS_CMD (commit 30, valid 29, x 27:14, y 13:0); bcm-voter.c tcs_cmd_gen: a zero vote is not valid, votes are clamped.
static inline uint32_t sheng_rpmh_vote_data(const ShengRpmhVote *v, int wake, int commit)
{
    if (!v->bcm) return wake ? v->wake_x : 0u;
    uint32_t x = wake ? v->wake_x : 0u, y = wake ? v->wake_y : 0u;
    if (x > 0x3fffu) x = 0x3fffu;
    if (y > 0x3fffu) y = 0x3fffu;
    return (commit ? 1u << 30 : 0u) | ((x || y) ? 1u << 29 : 0u) | x << 14 | y;
}

// Both sets for count votes (<= 8): the sleep set in TCS 3 and 4, the wake set in TCS 5 and 6, four commands per TCS, in order; a
// TCS left unused is emptied. Returns the number of writes, 0 when count is 0 or above 8, capacity is short, or a VCD run would be cut
// at the end of a TCS (its commit would be lost there).
static inline unsigned sheng_sleep_rpmh_plan(const QcomRscLayout *l, const ShengRpmhVote *v, unsigned count, QcomRpmhWrite *w,
                                             unsigned capacity)
{
    if (!count || count > SHENG_SLEEP_VOTES_MAX) return 0;
    for (unsigned i = SHENG_RSC_SET_CMDS - 1; i + 1 < count; i += SHENG_RSC_SET_CMDS)
        if (v[i].bcm && !sheng_rpmh_bcm_commit(v, count, i)) return 0;
    unsigned n = 0;
    for (unsigned set = 0; set < 2; ++set) {
        const unsigned first = set ? SHENG_RSC_WAKE_TCS : SHENG_RSC_SLEEP_TCS;
        for (unsigned t = 0; t < SHENG_RSC_SET_TCS; ++t) {
            const unsigned at = t * SHENG_RSC_SET_CMDS;
            const unsigned left = count > at ? count - at : 0;
            const unsigned take = left < SHENG_RSC_SET_CMDS ? left : SHENG_RSC_SET_CMDS;
            if (!take) {
                const unsigned m = qcom_rpmh_invalidate(l, first + t, w + n, capacity - n);
                if (!m) return 0;
                n += m;
                continue;
            }
            uint32_t addresses[SHENG_RSC_SET_CMDS], values[SHENG_RSC_SET_CMDS];
            for (unsigned c = 0; c < take; ++c) {
                addresses[c] = v[at + c].address;
                values[c] = sheng_rpmh_vote_data(&v[at + c], (int)set, sheng_rpmh_bcm_commit(v, count, at + c));
            }
            const unsigned m = qcom_rpmh_set_request(l, first + t, addresses, values, take, (int)set, w + n, capacity - n);
            if (!m) return 0;
            n += m;
        }
    }
    return n;
}

// Empties all four set TCSes (after the wake, or when the control is turned off).
static inline unsigned sheng_sleep_rpmh_clear(const QcomRscLayout *l, QcomRpmhWrite *w, unsigned capacity)
{
    if (capacity < 2 * SHENG_RSC_SET_TCS) return 0;
    unsigned n = 0;
    for (unsigned t = 0; t < SHENG_RSC_SET_TCS; ++t) {
        n += qcom_rpmh_invalidate(l, SHENG_RSC_SLEEP_TCS + t, w + n, capacity - n);
        n += qcom_rpmh_invalidate(l, SHENG_RSC_WAKE_TCS + t, w + n, capacity - n);
    }
    return n;
}

// ---- PDC wake pins (qcom-pdc.c) ----
#define SHENG_PDC_BASE UINT64_C(0x0b220000)
#define SHENG_PDC_MAP_SIZE UINT64_C(0x2000)
#define SHENG_PDC_VERSION_REG 0x1000u
#define SHENG_PDC_ENABLE_BANK 0x10u        // before 3.2: one bit per pin
#define SHENG_PDC_IRQ_CFG 0x110u           // IRQ_i_CFG, one word per pin
#define SHENG_PDC_CFG_ENABLE (1u << 3)     // from 3.2
#define SHENG_PDC_TYPE_MASK 7u
#define SHENG_PDC_LEVEL_HIGH 4u            // pdc_irq_config_bits PDC_LEVEL_HIGH (0b100)
#define SHENG_PDC_LID_PIN 120u             // pinctrl-sm8550.c sm8550_pdc_map {171, 120}
#define SHENG_PDC_POWER_PIN 1u             // the SPMI arbiter's apps interrupt
#define SHENG_PDC_NO_SPI 0xffffffffu
#define SHENG_PDC_LID_INTID (32u + 635u)

static inline int sheng_pdc_v32(uint32_t version) {return (version & 0xffff00u) >= 0x030200u;}
static inline uint32_t sheng_pdc_cfg_offset(uint32_t pin) {return SHENG_PDC_IRQ_CFG + 4u * pin;}
static inline uint32_t sheng_pdc_bank_offset(uint32_t pin) {return SHENG_PDC_ENABLE_BANK + 4u * (pin / 32u);}

// sm8550.dtsi qcom,pdc-ranges: <pin base, GIC SPI base, count>.
static inline uint32_t sheng_pdc_spi(uint32_t pin)
{
    static const uint32_t ranges[5][3] = {{0, 480, 94}, {94, 609, 31}, {125, 63, 1}, {126, 716, 12}, {138, 251, 5}};
    for (unsigned r = 0; r < 5; ++r)
        if (pin >= ranges[r][0] && pin < ranges[r][0] + ranges[r][2]) return ranges[r][1] + pin - ranges[r][0];
    return SHENG_PDC_NO_SPI;
}

// A pin's IRQ_i_CFG with its type set and, from 3.2, its enable; before 3.2 bit 3 is left as it was (the enable is in the bank).
static inline uint32_t sheng_pdc_cfg_word(uint32_t cfg, uint32_t type, int enable, int v32)
{
    uint32_t out = (cfg & ~SHENG_PDC_TYPE_MASK) | (type & SHENG_PDC_TYPE_MASK);
    if (v32) out = enable ? out | SHENG_PDC_CFG_ENABLE : out & ~SHENG_PDC_CFG_ENABLE;
    return out;
}

static inline uint32_t sheng_pdc_bank_word(uint32_t bank, uint32_t pin, int enable)
{
    const uint32_t bit = 1u << (pin % 32u);
    return enable ? bank | bit : bank & ~bit;
}

// Level high means open: a lid open as the sleep began would wake the system at once, so the pin is armed only when it was closed.
static inline int sheng_pdc_lid_arm(uint32_t control, int closed_when_sleep_began)
{
    return (control & SHENG_SLEEP_SYS_PDC_LID) && closed_when_sleep_began;
}

// The lid's PDC line (SPI 635) is masked at the GIC while awake: on cd88cg it fired about 184,000 times a second awake although the
// PDC pin was off, so it is unmasked only for a sleep (the will-sleep notification), and only when bit 2 is set and it is attached.
// It is masked again at once if it fires awake, and after the wake.
static inline int sheng_pdc_lid_window(uint32_t control, int attached)
{
    return (control & SHENG_SLEEP_SYS_PDC_LID) && attached;
}

#ifdef __cplusplus
}
#endif
#endif
