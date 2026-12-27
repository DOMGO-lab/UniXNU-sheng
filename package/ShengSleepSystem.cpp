// SPDX-License-Identifier: BSD-2-Clause-Patent
// System-level platform sleep (ShengSleepSystem.h; HANDOFF TODO-3.1, second stage). kern.unixnu_sleep_system (default 0) selects what
// ShengSleep.cpp's prepare and restore do around ArmCpu's wait, on the boot core with interrupts masked and the other cores off:
// - bit 1: the apps RSC (DRV2) gets a sleep set that drops the apps votes the drivers hold (CpuFreqProbe's DDR/LLCC BCMs once it has
//   voted, plus VideoProbe's coupled mxc.lvl once it has voted) and a wake set that puts them back; both are emptied after the wait.
// - bit 2: the lid's PDC pin (120 -> SPI 635, level high = open) is armed when the lid was closed as the sleep began, so that the lid
//   still wakes the system after the GIC lost power. Its SPI is attached once at runtime (armcpu_spi_attach) so that ArmCpu keeps and
//   routes it during the wait. On cd88cg the line fired about 184,000 times a second awake although the pin was off (bank bit clear),
//   which starved the system, so the line is masked at the GIC while awake: it is unmasked by the will-sleep notification for the
//   sleep only, masked again by its handler the moment it fires awake and after the wake. [sleep sys pdc] keeps the PDC and lid
//   readbacks taken when the pin was turned off and at the first awake interrupt, to find what holds the line.
// - bit 4: the sleep set also drops xo.lvl (QcomDwc3 votes 3 for USB; the wake set puts 3 back).
// - bit 8: the sleep set also drops VideoProbe's mmcx.lvl vote (separate from bit 1 because MDSS_CORE_GDSC shares MMCX).
// - bit 16: the sleep set also drops VideoProbe's MM1 (bcm_mm1) vote.
// Everything is looked up and mapped the first time the control is set, in thread context; nothing is allocated in prepare. State is
// on the heap: the kernel's __DATA has little room left.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <string.h>
extern "C" {
#include "ShengSleepSystem.h"
#include "ShengSleep.h"
#include "TouchBoard.h"
}

extern "C" unsigned sheng_cpufreq_mem_sleep_votes(ShengRpmhVote *out, unsigned capacity) __attribute__((weak_import));   // CpuFreqProbe
extern "C" int sheng_video_sleep_votes(void) __attribute__((weak_import));                                               // VideoProbe
extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" int armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));   // no lock: usable from the handler

extern "C" {
volatile uint32_t sheng_sleep_system_enabled;
}

namespace {
constexpr uint64_t kRsc = 0x17a20000, kRscSize = 0x10000, kCmdDb = 0x81c60000, kCmdDbSize = 0x20000;
constexpr uint32_t kRscTcs = 0xd00;
constexpr uint32_t kLevelNominal = 256;   // RPMH_REGULATOR_LEVEL_NOM, VideoProbe's vote
constexpr uint32_t kXoOn = 3;             // QcomDwc3's xo.lvl vote

// [0] sleeps with the sets written, [1] times the sets were emptied, [2] votes in the last sets, [3] PDC version, [4] sleeps with the
// lid pin armed, [5] wakes the lid's PDC line answered (ShengSleep.cpp), [6] last error (negative step), [7] lid PDC interrupts awake.
struct SysState {
    IOMemoryMap *rscMap, *pdcMap;
    uintptr_t rsc, pdc;
    QcomRscLayout layout;
    uint32_t xo, mmcx, mxc, mm1, mmcxLevel, mxcLevel;
    uint32_t lidSavedCfg, lidSavedBank, lidOriginalCfg;
    bool v32, attached, lidArmed, setsWritten, ready, windowOpen;
    bool mmAllowed;
    IOMemoryMap *lidMap;
    uintptr_t lid;      // TLMM page of GPIO 171, read only (IO bit 0: high when open)
    uint32_t stats[8];
    // [0] PDC bank word and [1] pin 120's IRQ_i_CFG after the pin was turned off at set-up, [2] bank, [3] cfg and [4] the lid's IO at the
    // first awake interrupt, [5] times the line was masked after firing awake.
    uint32_t pdcDiag[6];
};
SysState *gSys;

uint32_t rd(uintptr_t base, uint32_t offset) {return *reinterpret_cast<volatile uint32_t *>(base + offset);}
void wr(uintptr_t base, uint32_t offset, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(base + offset) = value;}
void barrier() {__asm__ volatile("dsb sy" ::: "memory");}

IOMemoryMap *mapRange(uint64_t base, uint64_t size, uintptr_t *va) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    *va = map ? static_cast<uintptr_t>(map->getVirtualAddress()) : 0;
    return map;
}

void applyWrites(const QcomRpmhWrite *w, unsigned n) {
    for (unsigned i = 0; i < n; ++i) wr(gSys->rsc, kRscTcs + w[i].offset, w[i].value);
    barrier();
}

// The lid's PDC pin off (its type left as it was).
void lidPinOff() {
    const uint32_t cfgAt = sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN);
    if (gSys->v32) {
        wr(gSys->pdc, cfgAt, rd(gSys->pdc, cfgAt) & ~SHENG_PDC_CFG_ENABLE);
    } else {
        const uint32_t bankAt = sheng_pdc_bank_offset(SHENG_PDC_LID_PIN);
        wr(gSys->pdc, bankAt, sheng_pdc_bank_word(rd(gSys->pdc, bankAt), SHENG_PDC_LID_PIN, 0));
    }
    barrier();
}

// The line fired awake (the wait itself never takes it here: interrupts are masked there): mask it at once so that a line held up
// cannot storm, note what the PDC and the lid read the first time, and turn the pin off.
void lidPdcIrq(void *) {
    if (armcpu_spi_mask) (void)armcpu_spi_mask(SHENG_PDC_LID_INTID, true);
    if (!gSys) return;
    SysState &s = *gSys;
    s.windowOpen = false;
    s.stats[7] = s.stats[7] + 1;
    s.pdcDiag[5] = s.pdcDiag[5] + 1;
    if (s.stats[7] == 1) {
        s.pdcDiag[2] = rd(s.pdc, sheng_pdc_bank_offset(SHENG_PDC_LID_PIN));
        s.pdcDiag[3] = rd(s.pdc, sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN));
        s.pdcDiag[4] = s.lid ? rd(s.lid, 4) : 0xffffffffu;
    }
    if (!s.lidArmed) lidPinOff();
}

// Thread context, the first time the control is set: the maps, the cmd-db addresses, the PDC version and the lid's SPI.
int setUp() {
    if (gSys && gSys->ready) return 0;
    if (!gSys) {
        gSys = static_cast<SysState *>(IOMallocZero(sizeof(SysState)));
        if (!gSys) return -1;
    }
    SysState &s = *gSys;
    if (!s.rscMap) s.rscMap = mapRange(kRsc, kRscSize, &s.rsc);
    if (!s.pdcMap) s.pdcMap = mapRange(SHENG_PDC_BASE, SHENG_PDC_MAP_SIZE, &s.pdc);
    if (!s.rsc || !s.pdc) {s.stats[6] = static_cast<uint32_t>(-2); return -2;}
    s.layout = qcom_rsc_layout(rd(s.rsc, 0));
    s.stats[3] = rd(s.pdc, SHENG_PDC_VERSION_REG);
    s.v32 = sheng_pdc_v32(s.stats[3]) != 0;
    // The addresses and levels the drivers voted, from the AOP's command database (cmd-db).
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    uintptr_t dbVa = 0;
    IOMemoryMap *dbMap = db ? mapRange(kCmdDb, kCmdDbSize, &dbVa) : nullptr;
    if (db && dbVa) {
        for (uint32_t i = 0; i < kCmdDbSize; i += 4) {const uint32_t w = rd(dbVa, i); memcpy(db + i, &w, 4);}
        QcomRpmhResource r;
        if (!qcom_cmd_db_find(db, kCmdDbSize, "xo.lvl", &r)) s.xo = r.address;
        if (!qcom_cmd_db_find(db, kCmdDbSize, "mmcx.lvl", &r) && !qcom_rpmh_level_index(&r, kLevelNominal, &s.mmcxLevel)) s.mmcx = r.address;
        if (!qcom_cmd_db_find(db, kCmdDbSize, "mxc.lvl", &r) && !qcom_rpmh_level_index(&r, kLevelNominal, &s.mxcLevel)) s.mxc = r.address;
        if (!qcom_cmd_db_find(db, kCmdDbSize, "MM1", &r)) s.mm1 = r.address;
    }
    OSSafeReleaseNULL(dbMap);
    if (db) IOFreeData(db, kCmdDbSize);
    if (!s.xo && !s.mmcx) {s.stats[6] = static_cast<uint32_t>(-3); return -3;}
    // The lid pin off before its SPI is enabled: a pin the boot loader left on with the lid open would hold the line up.
    s.lidOriginalCfg = rd(s.pdc, sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN));
    lidPinOff();
    s.pdcDiag[0] = rd(s.pdc, sheng_pdc_bank_offset(SHENG_PDC_LID_PIN));
    s.pdcDiag[1] = rd(s.pdc, sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN));
    if (!s.lidMap) s.lidMap = mapRange(TB_TLMM_BASE + uint64_t(SHENG_SLEEP_LID_GPIO) * TB_GPIO_STRIDE, TB_GPIO_STRIDE, &s.lid);
    if (armcpu_spi_attach && sheng_pdc_spi(SHENG_PDC_LID_PIN) + 32u == SHENG_PDC_LID_INTID) {
        const IOReturn rc = static_cast<IOReturn>(armcpu_spi_attach(SHENG_PDC_LID_INTID, false, lidPdcIrq, nullptr, nullptr, nullptr));
        s.attached = rc == kIOReturnSuccess && armcpu_spi_mask;
        if (s.attached) (void)armcpu_spi_mask(SHENG_PDC_LID_INTID, true);   // off while awake (sheng_pdc_lid_window)
        else s.stats[6] = static_cast<uint32_t>(-4);
    }
    s.mmAllowed = true;
    s.ready = true;
    return 0;
}

// The apps votes held now, in the order the sets take them: the BCMs grouped by VCD as CpuFreqProbe sends them, then VideoProbe's
// (mxc.lvl always with RPMh; mmcx.lvl gated by bit 8; MM1 gated by bit 16), then optional xo.lvl.
unsigned gatherVotes(ShengRpmhVote *v, uint32_t control) {
    SysState &s = *gSys;
    unsigned n = sheng_cpufreq_mem_sleep_votes ? sheng_cpufreq_mem_sleep_votes(v, SHENG_SLEEP_VOTES_MAX) : 0;
    if (n > SHENG_SLEEP_VOTES_MAX) n = 0;
    if (sheng_video_sleep_votes && sheng_video_sleep_votes()) {
        if (s.mxc && n < SHENG_SLEEP_VOTES_MAX) v[n++] = {s.mxc, s.mxcLevel, 0, 0, 0};
        if (s.mmAllowed && sheng_sleep_system_want_mmcx(control) && s.mmcx && n < SHENG_SLEEP_VOTES_MAX)
            v[n++] = {s.mmcx, s.mmcxLevel, 0, 0, 0};
        if (s.mmAllowed && sheng_sleep_system_want_mm1(control) && s.mm1 && n < SHENG_SLEEP_VOTES_MAX)
            v[n++] = {s.mm1, 0, 1, 1, 0xff};   // bcm_mm1 enable mask (VideoProbe: BCM_TCS_CMD(1, 1, 0, 1))
    }
    if ((control & SHENG_SLEEP_SYS_XO) && s.xo && n < SHENG_SLEEP_VOTES_MAX) v[n++] = {s.xo, kXoOn, 0, 0, 0};
    return n;
}
}  // namespace

// Gate MMCX/MM1 sleep-set drops on confirmed display standby quiesce (default allowed if never set).
extern "C" void sheng_sleep_system_set_mm_allowed(int allowed) {
    if (gSys) gSys->mmAllowed = allowed != 0;
}

// Before ArmCpu's wait. lid_closed: the lid was closed as the sleep began and the user lets it wake the system.
extern "C" void sheng_sleep_system_prepare(int lid_closed) {
    const uint32_t control = __atomic_load_n(&sheng_sleep_system_enabled, __ATOMIC_ACQUIRE);
    if (!control || !gSys || !gSys->ready) return;
    SysState &s = *gSys;
    if (control & SHENG_SLEEP_SYS_RPMH) {
        ShengRpmhVote votes[SHENG_SLEEP_VOTES_MAX];
        const unsigned count = gatherVotes(votes, control);
        QcomRpmhWrite writes[2 * SHENG_RSC_SET_TCS * (3 * SHENG_RSC_SET_CMDS + 1)];
        const unsigned n = count ? sheng_sleep_rpmh_plan(&s.layout, votes, count, writes, sizeof writes / sizeof writes[0]) : 0;
        s.stats[2] = count;
        if (n) {
            applyWrites(writes, n);
            s.setsWritten = true;
            s.stats[0] = s.stats[0] + 1;
        } else if (count) {
            s.stats[6] = static_cast<uint32_t>(-5);
        }
    }
    if (s.attached && sheng_pdc_lid_arm(control, lid_closed)) {
        const uint32_t cfgAt = sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN), bankAt = sheng_pdc_bank_offset(SHENG_PDC_LID_PIN);
        s.lidSavedCfg = rd(s.pdc, cfgAt);
        s.lidSavedBank = s.v32 ? 0 : rd(s.pdc, bankAt);
        s.lidArmed = true;
        wr(s.pdc, cfgAt, sheng_pdc_cfg_word(s.lidSavedCfg, SHENG_PDC_LEVEL_HIGH, 1, s.v32));
        if (!s.v32) wr(s.pdc, bankAt, sheng_pdc_bank_word(s.lidSavedBank, SHENG_PDC_LID_PIN, 1));
        barrier();
        s.stats[4] = s.stats[4] + 1;
    }
}

// After the wait (or after the power-down, from ArmCpu's wake path): the sets emptied and the lid pin as it was.
extern "C" void sheng_sleep_system_restore(void) {
    if (!gSys || !gSys->ready) return;
    SysState &s = *gSys;
    if (s.setsWritten) {
        QcomRpmhWrite writes[2 * SHENG_RSC_SET_TCS];
        applyWrites(writes, sheng_sleep_rpmh_clear(&s.layout, writes, 2 * SHENG_RSC_SET_TCS));
        s.setsWritten = false;
        s.stats[1] = s.stats[1] + 1;
    }
    if (s.lidArmed) {
        if (!s.v32) wr(s.pdc, sheng_pdc_bank_offset(SHENG_PDC_LID_PIN), s.lidSavedBank);
        wr(s.pdc, sheng_pdc_cfg_offset(SHENG_PDC_LID_PIN), s.lidSavedCfg);
        barrier();
        s.lidArmed = false;
    }
}

// The will-sleep notification (thread context): the lid's line on for this sleep, so that ArmCpu keeps it as a wake source.
extern "C" void sheng_sleep_system_will_sleep(void) {
    if (!gSys || !gSys->ready) return;
    if (!sheng_pdc_lid_window(__atomic_load_n(&sheng_sleep_system_enabled, __ATOMIC_ACQUIRE), gSys->attached)) return;
    gSys->windowOpen = true;
    (void)armcpu_spi_mask(SHENG_PDC_LID_INTID, false);
}

// The system is awake again (or did not sleep): the lid's line off.
extern "C" void sheng_sleep_system_did_wake(void) {
    if (!gSys || !gSys->attached) return;
    gSys->windowOpen = false;
    (void)armcpu_spi_mask(SHENG_PDC_LID_INTID, true);
}

// For BootDiagExport.c's [sleep sys pdc] row; 0 before the first set.
extern "C" int sheng_sleep_system_pdc_diag(uint32_t out[6]) {
    if (!gSys) return 0;
    for (unsigned i = 0; i < 6; ++i) out[i] = gSys->pdcDiag[i];
    return 1;
}

// ShengSleep.cpp's should_wake took the lid's PDC line.
extern "C" void sheng_sleep_system_note_pdc_wake(void) {
    if (gSys) gSys->stats[5] = gSys->stats[5] + 1;
}

// The INTID ShengSleep.cpp lists as a wake source: the lid's PDC line once it is attached, else 0.
extern "C" uint32_t sheng_sleep_system_wake_spi(void) {
    return gSys && gSys->attached ? SHENG_PDC_LID_INTID : 0u;
}

// kern.unixnu_sleep_system: 0 for a read (returns the value), else set. Returns 0, -1 without memory, -2 a bad value or a map that
// failed, -3 no cmd-db, -4 the lid line could not be attached (bit 2 asked).
extern "C" int sheng_sleep_system_control(int set, int value) {
    if (!set) return static_cast<int>(__atomic_load_n(&sheng_sleep_system_enabled, __ATOMIC_ACQUIRE));
    if (!sheng_sleep_system_valid(value)) return -2;
    if (value) {
        const int rc = setUp();
        if (rc) return rc;
        if ((static_cast<uint32_t>(value) & SHENG_SLEEP_SYS_PDC_LID) && !gSys->attached) return -4;
    }
    __atomic_store_n(&sheng_sleep_system_enabled, static_cast<uint32_t>(value), __ATOMIC_RELEASE);
    return 0;
}

// For BootDiagExport.c's [sleep sys] row: copies the counters, returns 0 before the first set.
extern "C" int sheng_sleep_system_stats(uint32_t out[8]) {
    if (!gSys) return 0;
    for (unsigned i = 0; i < 8; ++i) out[i] = gSys->stats[i];
    return 1;
}
