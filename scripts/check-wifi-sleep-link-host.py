#!/usr/bin/env python3
"""Host tests of the Wi-Fi link across platform sleep (HANDOFF TODO-3.2): package/ShengWifiSleepLink.h with
package/tests/wifi_sleep_link_host.c, then the wiring (WifiNet.cpp, WifiProbe.cpp, BootDiagExport.c)."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'wifi-sleep-link-host'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                    str(PACKAGE / 'tests/wifi_sleep_link_host.c'), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
    sys.stderr.write(result.stderr)
    if result.returncode != 0:
        raise SystemExit('FAIL: wifi sleep link host tests')
    print(result.stdout.strip())


def fail(message):
    raise SystemExit(f'FAIL: {message}')


net = (PACKAGE / 'WifiNet.cpp').read_text()
for marker in ('ShengWifiSleepLink.h', 'nw_wifi_m3_request', 'nw_wifi_m3_state', 'nw_wifi_teardown_pending', 'sheng_wifi_link_l2',
               'sheng_wifi_sleep_reached', 'SHENG_WIFI_SLEEP_M3', 'SHENG_WIFI_SLEEP_L2'):
    if marker not in net:
        fail(f'WifiNet.cpp missing {marker!r}')
# The wake undoes the steps in reverse: the link back up before M0 is asked for, the radio last.
wake = net[net.rindex('void sleep_radio_leave() {'):net.rindex('void sleep_radio_request(')]
if not wake.index('sheng_wifi_link_l2(0)') < wake.index('nw_wifi_m3_request(0)') < wake.rindex('submit_power_on_locked();'):
    fail('the wake must take the link out of L2, then out of M3, then turn the radio on')

probe = (PACKAGE / 'WifiProbe.cpp').read_text()
for marker in ('ShengWifiSleepLink.h', 'extern "C" int sheng_wifi_link_l2', 'sheng_pcie_cfg_save_list', 'sheng_pcie_pmcsr_word',
               'SHENG_PCIE_ELBI_PME_TURNOFF', 'sheng_pcie_ltssm_l2', 'sheng_pcie_link_up', 'SHENG_PCIE_PERST_GPIO', 'gLinkParkRequest',
               'gLinkParked', 'SHENG_PCIE_PARF_MAP_SIZE', 'sheng_pcie_sid_crc8', 'sheng_pcie_mem_window_word'):
    if marker not in probe:
        fail(f'WifiProbe.cpp missing {marker!r}')
# Exiting L2_IDLE on SM8550 DWC requires full host controller + QMP PHY reset, T_PVPERL settle with REFCLK/PHY stable,
# PERST# deassert, LTSSM_EN, iATU, CRS check, D0 before config restore, and ASPM restore from saved state.
l2_fn = probe[probe.index('extern "C" int sheng_wifi_link_l2'):probe.index('struct ControlClient')]
l2_enter = l2_fn[:l2_fn.index('if (!s.down) return 0;')]
l2_exit = l2_fn[l2_fn.index('if (!s.down) return 0;'):]
for step in ('s.aspmWasOn', 'sheng_pcie_cmd_disable_word', 'pcieHostTeardown('):
    if step not in l2_enter:
        fail(f'sheng_wifi_link_l2 enter path missing {step!r}')
for step in ('enablePcieGdscs(g)', 'gccUpdate32(&g[kVote0 / 4]', 'kTcsrClkref', 'pcieHostReinit(', 'SHENG_PCIE_T_PVPERL_MS', 'perst(s, 1);', 'SHENG_PCIE_PARF_LTSSM_EN',
             'pcieSetupAtu(', 'gCfg[0] != 0x110717cbu', 's.aspmWasOn'):
    if step not in l2_exit:
        fail(f'sheng_wifi_link_l2 exit path missing {step!r}')
if not (l2_exit.index('enablePcieGdscs(g)') < l2_exit.index('gccUpdate32(&g[kVote0 / 4]') < l2_exit.index('pcieHostReinit(')):
    fail('sheng_wifi_link_l2 exit must confirm GDSCs and serialized GCC votes before pcieHostReinit')
for marker in ('kGdscSleepVote = 0x52024', 'kGdscCfgPowerUpComplete = 1u << 16', 'kGdscRetainFf = 1u << 11',
               'kBcmVoteSh1 = 1u << 30 | 1u << 29 | 1u', 'kBcmVoteCn0 = 1u << 30 | 1u << 29 | 1u << 14 | 1u',
               'sm8550_gcc_update32'):
    if marker not in probe:
        fail(f'WifiProbe.cpp missing #325 invariant {marker!r}')
rails_fn = probe[probe.index('int powerRails('):probe.index('IOLock *gWcnLock;')]
if not (rails_fn.index('if (!haveSn7 || !haveSh1 || !haveCn0)') < rails_fn.index('send(bcmSn7.address,') <
        rails_fn.index('send(bcmSh1.address, kBcmVoteSh1)') < rails_fn.index('send(bcmCn0.address, kBcmVoteCn0)')):
    fail('powerRails must validate all required rails & BCMs before voting SN7/SH1/CN0')
gpu_probe = (PACKAGE / 'GpuPowerProbe.cpp').read_text()
if 'sm8550_gcc_update32(reg, 0u, bits)' not in gpu_probe:
    fail('GpuPowerProbe.cpp must serialize GCC 0x52000 GPLL0 votes through sm8550_gcc_update32')
if not (l2_exit.index('pcieHostReinit(') < l2_exit.index('SHENG_PCIE_T_PVPERL_MS') < l2_exit.index('perst(s, 1);')
        < l2_exit.index('SHENG_PCIE_PARF_LTSSM_EN') < l2_exit.index('pcieSetupAtu(') < l2_exit.index('gCfg[0] != 0x110717cbu')):
    fail('sheng_wifi_link_l2 exit order must be: host reinit -> T_PVPERL -> PERST# high -> LTSSM -> iATU -> endpoint CRS check')
if not l2_exit.index('sheng_pcie_pmcsr_word(') < l2_exit.index('s.saved[i]'):
    fail('sheng_wifi_link_l2 exit must transition endpoint to D0 before restoring saved config space')
# The worker must not touch the endpoint while the link is down: the park gate comes before nw_wifi_step in the loop.
loop = probe[probe.index('for (uint64_t n = 0;; ++n) {'):]
if not loop.index('gLinkParkRequest') < loop.index('nw_wifi_step()'):
    fail('the wireless worker must check the park request before it steps the stack')

export = (PACKAGE / 'BootDiagExport.c').read_text()
handler = export[export.index('static int unixnu_wifi_sleep_off'):]
handler = handler[:handler.index('SYSCTL_PROC')]
if 'sheng_wifi_sleep_level_valid' not in handler and 'value > 3' not in handler:
    fail('kern.unixnu_wifi_sleep_off must accept 0..3')
for marker in ('[wifi sleep]', 'm3=', 'l2='):
    if marker not in export:
        fail(f'BootDiagExport.c missing {marker!r}')
builder = (ROOT / 'scripts/build-ath12k-wifi.py').read_text()
for name in ('_nw_wifi_m3_request', '_nw_wifi_m3_state'):
    if f"'{name}'" not in builder:
        fail(f'build-ath12k-wifi.py must keep {name} (every other module global becomes _nwk_...)')
print('wifi sleep link wiring: PASS')

# Run both production entry points with simulated MMIO. The RSC consumes the
# real QcomRpmh descriptors and can leave a selected request incomplete.
def section(start, end):
    offset = probe.index(start)
    return probe[offset:probe.index(end, offset)]


with tempfile.TemporaryDirectory(prefix='wifi-power-') as tmp:
    out = Path(tmp)
    (out / 'wifi-power.inc').write_text(
        section('constexpr uint64_t kGcc =', 'struct Window {') +
        section('void setPin(', '// ---- PMIC state') +
        section('struct Rail {', 'int powerRails(') +
        section('constexpr uint64_t kMemBase', '// ---- stage 5') +
        section('struct LinkSleep {', 'LinkSleep *gLinkSleep;'))
    (out / 'wifi-sequences.inc').write_text(
        section('int powerRails(', '// The MEM window') +
        section('void bringUp(', 'void wifiThread(') +
        section('extern "C" int sheng_wifi_link_l2(', '\nnamespace {'))
    (out / 'gpu-votes.inc').write_text(
        gpu_probe[gpu_probe.index('bool clockWrite('):gpu_probe.index('// Every row the probe ever set')])
    driver = out / 'wifi-power.cpp'
    driver.write_text(r'''
#include <cassert>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <sys/mman.h>
#include <vector>
#include "QcomRpmh.h"
#include "WcnPower.h"
#include "ShengWifiSleepLink.h"
#include "WifiPcieTables.h"
#include "GpuPowerBoard.h"
using IOLock = std::mutex;
IOLock *IOLockAlloc() { return new IOLock; }
void IOLockFree(IOLock *l) { delete l; }
void IOLockLock(IOLock *l) { l->lock(); }
void IOLockUnlock(IOLock *l) { l->unlock(); }
struct Window { volatile uint32_t *va; uint64_t base = 0; };
void IODelay(unsigned);
extern "C" bool sm8550_gcc_update32(volatile uint32_t *, uint32_t, uint32_t) __attribute__((weak_import));
#include "wifi-power.inc"

uint32_t gcc[0x80000/4], tlmm[0x60000/4], rsc[0x10000/4], db[kCmdDbSize/4], ref[0x1000/4];
// PARF, DBI and PHY share an inaccessible page range until host admission.
// This also catches a stray raw read outside pcieHostReinit().
constexpr size_t controllerSize = 0x4000;
uint32_t cfg[64], *gCfg = cfg, *gDbi;
uint32_t native_wifi_stats[29], native_wifi_pmic[32], native_wifi_ldo[24], native_wifi_pon[12];
unsigned maps, hosts, commands, failCommand, badRail, rails, failGcc, logs, waitUs;
std::vector<unsigned> disabled, bcm;
bool irqOnly, joinBt, lostCompletion, stuckBusy;
bool phyReady;
uint64_t failMap;
uint32_t ltssmAtRelease;
LinkSleep linkState;
LinkSleep *linkSleep() { return &linkState; }
uint32_t gPcieCap = 1, gMsiCap = 1, gLinkParkRequest, gLinkParked, gAspmEnabled, gAspmReady;
IOLock *gAspmLock;
bool gMsiAttached;
struct { uint64_t iova; } gArena;
enum { kMsiAddrLo, kMsiAddrHi, kMsiMask0, kMsiEnable0 };
void sheng_wifi_wake() {}
void applyWifiAspmLocked(bool) {}
void unpark() { gLinkParkRequest = 0; }
void perst(LinkSleep &, int) {}
void pcieHostTeardown(volatile uint32_t *, volatile uint32_t *, volatile uint32_t *, volatile uint32_t *) { abort(); }
bool pcieHostReinit(volatile uint32_t *, volatile uint32_t *, volatile uint32_t *, volatile uint32_t *,
                    unsigned *, uint8_t * = nullptr) {
    ++hosts;
    assert(!mprotect(gDbi, controllerSize, PROT_READ | PROT_WRITE));
    // Reach the mapping faults only after the simulated link enters L0.
    gDbi[kPortDebug0 / 4] = failMap ? 0x11u : 0u;
    gDbi[kPortDebug1 / 4] = failMap ? 1u << 4 : 0u;
    gDbi[kParfLtssm / 4] = 0x20u;
    return phyReady;
}
void pcieSetupAtu(volatile uint32_t *, bool) { abort(); }
void endpointProbe(volatile uint32_t *, volatile uint32_t *, volatile uint32_t *) { abort(); }
void native_wifi_logf(int, const char *, ...) { ++logs; }
uint64_t mach_absolute_time() { return waitUs * 1000ull; }
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
uint64_t pNow() { return waitUs; }
void *IOMallocData(size_t n) { return malloc(n); }
void IOFreeData(void *p, size_t) { free(p); }
bool mapWindow(Window &w, uint64_t base, uint64_t) {
    if (base == failMap) return false;
    ++maps;
    w.base = base;
    w.va = base == kGcc ? gcc : base == kCmdDb ? db : base == kRscDrv ? rsc :
           base == kTcsrClkref ? ref : gDbi;
    return true;
}
void release(Window &w) {
    if (!w.va) return;
    assert(maps);
    if (w.base == kParf && hosts) {
        ltssmAtRelease = w.va[kParfLtssm / 4];
        assert(!mprotect(gDbi, controllerSize, PROT_NONE));
    }
    --maps;
    w = {};
}
extern "C" bool sm8550_gcc_update32(volatile uint32_t *reg, uint32_t clear, uint32_t set) {
    if (reg == &gcc[failGcc / 4]) return false;
    *reg = (*reg & ~clear) | set;
    return true;
}
struct Pmic { Window obs; int arb; } gPmic;
void pmicPrepare() { native_wifi_pmic[10] = 0xff; }
void pmicSurvey(bool) {}
void pmicFind1800(Pmic &, uint32_t *) {}
int pmicApid(Pmic &, unsigned ppid, int *) {
    for (int i = 0; i < 6; ++i) if (kRails[i].ppid == ppid) return i;
    return -1;
}
int br_read8(volatile uint32_t *, int *, int apid, unsigned reg, uint8_t *en) {
    assert(reg == 0x46 && apid != 1);
    *en = (rails & (1u << apid)) ? 0x80 : 0;
    return 0;
}
void IOSleep(unsigned ms) {
    waitUs += ms * 1000;
    if (joinBt && ms == 60) assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
}
void IODelay(unsigned us) {
    waitUs += us;
    gcc[kAuxRcg / 4] = gcc[kRchngRcg / 4] = 0;
    const auto l = qcom_rsc_layout(rsc[0]);
    auto *t = rsc + kRscTcs / 4;
    if (!(t[l.control / 4] & (1u << 24))) return;
    t[l.control / 4] &= ~(1u << 24);
    assert(t[l.irq_clear / 4] == 1 && t[l.cmd_enable / 4] == 1);
    const unsigned addr = t[l.cmd_addr / 4], value = t[l.cmd_data / 4];
    const bool done = ++commands != failCommand;
    t[l.irq_status / 4] = 2u | unsigned(done && irqOnly);
    t[(l.cmd_data + 4) / 4] = done && !irqOnly ? (1u << 16) : (1u << 8);
    if (stuckBusy) t[l.status / 4] = 0;
    if (!done && !lostCompletion) return;
    const unsigned i = (addr >> 8) - 1;
    if (i >= 6) bcm.push_back(value);
    else if ((addr & 255u) == 4u) {
        if (!value) { disabled.push_back(i); rails &= ~(1u << i); }
        else if (i != badRail) rails |= 1u << i;
    }
}
#include "wifi-sequences.inc"

namespace gpu {
unsigned mode() { return 6; }
constexpr uint64_t kLen[5] = {0, GPB_GCC_SIZE};
uintptr_t gVa[5] = {};
#include "gpu-votes.inc"
}

void reset(unsigned count = 9, unsigned version = 3) {
    assert(maps == 0);
    assert(!mprotect(gDbi, controllerSize, PROT_NONE));
    memset(gcc, 0, sizeof(gcc));
    memset(rsc, 0, sizeof(rsc));
    memset(tlmm, 0, sizeof(tlmm));
    db[1] = QCOM_CMD_DB_MAGIC;
    db[2] = 1;
    db[3] = count << 16;
    const char *names[] = {"SN7", "SH1", "CN0"};
    for (unsigned i = 0; i < count; ++i) {
        auto *entry = &db[36 + 6 * i];
        strcpy(reinterpret_cast<char *>(entry), i < 6 ? kRails[i].name : names[i - 6]);
        entry[4] = (i + 1) << 8;
    }
    rsc[0] = version << 16;
    rsc[kRscTcs / 4] = 0x82;
    rsc[(kRscTcs + qcom_rsc_layout(rsc[0]).status) / 4] = 1;
    for (auto off : {kGdsc, kPhyGdsc}) {
        gcc[off / 4] = kGdscPwrOn;
        gcc[off / 4 + 1] = kGdscCfgPowerUpComplete;
    }
    gWcnOwners = rails = hosts = commands = failCommand = failGcc = logs = waitUs = 0;
    badRail = 99;
    irqOnly = joinBt = lostCompletion = stuckBusy = false;
    phyReady = false;
    failMap = ltssmAtRelease = 0;
    disabled.clear(); bcm.clear();
    linkState = {};
    linkState.down = true;
    linkState.parf.va = gDbi;
    linkState.perst.va = tlmm + kPerst * 1024;
    gLinkParkRequest = gLinkParked = 1;
    ref[0x100 / 4] = 0;
}

int main() {
    gDbi = static_cast<uint32_t *>(mmap(nullptr, controllerSize, PROT_NONE, MAP_ANON | MAP_PRIVATE, -1, 0));
    assert(gDbi != MAP_FAILED);
    reset(5); // Missing shared supply, before even a mode or voltage request.
    assert(sheng_wcn_power_get(0) == EIO && !commands && disabled.empty() && !gWcnOwners);
    reset(8);
    assert(sheng_wcn_power_get(0) == EIO && !commands && disabled.empty() && !gWcnOwners);
    assert(rsc[kRscTcs / 4] == 0x82);
    reset();
    failCommand = 1;
    assert(sheng_wcn_power_get(0) == EIO && commands == 1 && disabled.empty() && !gWcnOwners);
    assert(waitUs == 20000 && bcm.empty() && rsc[kRscTcs / 4] == 0x82);
    reset();
    const auto layout = qcom_rsc_layout(rsc[0]);
    auto *t = rsc + kRscTcs / 4;
    t[layout.status / 4] = 0;
    assert(sheng_wcn_power_get(0) == EIO && waitUs == 10000 && !commands && !gWcnOwners);
    assert(!t[layout.cmd_enable / 4] && !t[layout.irq_clear / 4] && t[0] == 0x82);
    reset();
    irqOnly = stuckBusy = true;
    assert(sheng_wcn_power_get(0) == EIO && commands == 1 && waitUs == 20000 && !gWcnOwners);
    assert(t[layout.cmd_enable / 4] == 1 && t[0] == 0x82 && bcm.empty());
    reset();
    failCommand = 3;
    lostCompletion = true;
    assert(sheng_wcn_power_get(0) == EIO && !gWcnOwners && !rails && bcm.empty());
    assert(disabled == std::vector<unsigned>{0});
    reset();
    badRail = 0;
    assert(sheng_wcn_power_get(0) == EIO && !gWcnOwners && bcm.empty() && disabled.empty());
    reset();
    rails = 1; // Already on. Only the new, TCS-confirmed ldob15 vote belongs to this attempt.
    badRail = 2;
    assert(sheng_wcn_power_get(0) == EIO && !gWcnOwners && rails == 1 && bcm.empty());
    assert(disabled == std::vector<unsigned>{1});
    reset();
    failCommand = 20; // SH1 failed after SN7.
    assert(sheng_wcn_power_get(0) == EIO && !gWcnOwners && bcm.size() == 1 && !rails);
    assert((disabled == std::vector<unsigned>{5,4,3,2,1,0}));
    reset(9, 2);
    irqOnly = true;
    assert(!sheng_wcn_power_get(0) && gWcnOwners == 1 && rails == 63 && commands == 21);
    assert(bcm.size() == 3 && bcm[1] == 0x60000001u && bcm[2] == 0x60004001u);
    assert((native_wifi_pmic[22] & 0xffffu) == 0x3d3du); // ldob15 has no APID.
    assert(!sheng_wcn_power_put(0) && !rails && rsc[kRscTcs / 4] == 0x82);
    reset();
    assert(!sheng_wcn_power_get(SHENG_WCN_BLUETOOTH));
    failCommand = 19;
    assert(sheng_wcn_power_get(SHENG_WCN_WLAN) == EIO && gWcnOwners == 2 && rails == 63);
    assert(disabled.empty() && bcm.empty() && rsc[kRscTcs / 4] == 0x82);

    Window g{gcc}, pins{tlmm};
    for (auto off : {0x6b020, 0x6b038, 0x6b03c, 0x6b01c, 0x10030, 0x6b054}) {
        reset();
        gcc[off / 4] = 1u << 31;
        bringUp(g, pins);
        assert(int(native_wifi_stats[0]) == -12 && !hosts && !maps && !gWcnOwners && !rails);
        assert(!tlmm[kWlanEn * 1024 + 1] && !tlmm[kPerst * 1024 + 1]);
        const auto start = waitUs;
        assert(sheng_wifi_link_l2(0) < 0 && !hosts && !maps && !ref[0x100 / 4]);
        assert(linkState.down && linkState.stats[5] == 1 && gLinkParkRequest && logs == 2);
        assert(waitUs - start == 2010);
    }
    reset();
    for (auto off : {0x6b020, 0x6b038, 0x10030}) gcc[off / 4] = 0x80000002u;
    for (auto off : {0x6b02c, 0x6b048, 0x1003c, 0x1004c, 0x10028}) gcc[off / 4] = 0x80000000u;
    assert(sheng_wifi_link_l2(0) == -5 && hosts == 1 && !maps);
    for (auto off : {0x6b03c, 0x6b01c, 0x6b054}) {
        reset();
        gcc[off / 4] = 0x80000002u;
        assert(sheng_wifi_link_l2(0) == -4 && !hosts && !maps);
    }
    for (unsigned fault = 0; fault < 3; ++fault) {
        reset();
        joinBt = true;
        if (!fault) gcc[kPhyGdsc / 4] = 0;
        if (fault == 1) failGcc = kVote8;
        if (fault == 2) gcc[0x6b038 / 4] = 0x80000000u;
        bringUp(g, pins);
        assert(int(native_wifi_stats[0]) == (!fault ? -11 : -12) && !hosts && !maps);
        assert(!tlmm[kWlanEn * 1024 + 1] && !tlmm[kPerst * 1024 + 1]);
        assert(sheng_wcn_power_owners() == 2 && disabled.empty() && rails == 63);
    }
    for (uint64_t fault : {uint64_t{0}, kAtu, kConfig}) {
        // No prior owner, Bluetooth joining during power-up, or an existing WLAN vote.
        for (unsigned keep : {0u, 1u << SHENG_WCN_BLUETOOTH, 1u << SHENG_WCN_WLAN}) {
            reset();
            joinBt = keep == (1u << SHENG_WCN_BLUETOOTH);
            if (keep == (1u << SHENG_WCN_WLAN)) assert(!sheng_wcn_power_get(SHENG_WCN_WLAN));
            phyReady = true;
            failMap = fault;
            bringUp(g, pins);
            assert(int(native_wifi_stats[0]) == (fault ? -17 : -16) && hosts == 1 && !maps);
            assert(native_wifi_stats[16] == (fault ? 0u : 1000u));
            assert(native_wifi_stats[6] == (0x20u | SHENG_PCIE_PARF_LTSSM_EN) && ltssmAtRelease == 0x20u);
            assert(!tlmm[kPerst * 1024 + 1] && !tlmm[kWlanEn * 1024 + 1]);
            assert(sheng_wcn_power_owners() == keep);
            if (keep) {
                assert(disabled.empty() && rails == 63);
                assert(!sheng_wcn_power_put(joinBt ? SHENG_WCN_BLUETOOTH : SHENG_WCN_WLAN));
            }
            assert(!rails && !gWcnOwners && !maps);
        }
    }
    reset();
    assert(!sheng_wcn_power_get(0));
    failGcc = kVote0;
    bringUp(g, pins);
    assert(gWcnOwners == 1 && disabled.empty() && !maps);
    // A GPU snapshot predates both PCIe's new votes and another voter's
    // withdrawal. Neither change may be overwritten by the GPU callback.
    reset();
    gpu::gVa[GPB_WIN_GCC_VOTE] = reinterpret_cast<uintptr_t>(&gcc[kVote0 / 4]);
    const auto stale = GPB_GPLL0_VOTES | (1u << 7);
    assert(gccUpdate32(&gcc[kVote0 / 4], 0, kVote0Bits));
    assert(!gpu::wr(nullptr, GPB_WIN_GCC_VOTE, GPB_GCC_PLL_VOTE, stale));
    assert(gcc[kVote0 / 4] == (kVote0Bits | GPB_GPLL0_VOTES));
    failGcc = kVote0;
    assert(gpu::wr(nullptr, GPB_WIN_GCC_VOTE, GPB_GCC_PLL_VOTE, stale) < 0);
    delete gWcnLock;
    assert(!munmap(gDbi, controllerSize));
}
''')
    flags = ['-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined', '-I', str(PACKAGE)]
    subprocess.run(['cc', '-std=c11', *flags, '-c', str(PACKAGE / 'QcomRpmh.c'), '-o', out / 'rpmh.o'], check=True)
    subprocess.run(['c++', '-std=c++17', *flags, str(driver), out / 'rpmh.o', '-o', out / 'power'], check=True)
    subprocess.run([out / 'power'], check=True)
    print('PASS: cold and L2 clock admission, RPMh completion, rollback, IRQ preservation and WCN ownership')
