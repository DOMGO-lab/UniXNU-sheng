#!/usr/bin/env python3
"""Host ASan/UBSan checks for ShengDisplayStandby.{h,cpp} and AppleARMBacklight BL_EN gating."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'kits/sheng' if (ROOT / 'kits/sheng').is_dir() else ROOT / 'package'

standby_src = (PACKAGE / 'ShengDisplayStandby.cpp').read_text()


def section(start, end):
    pos = standby_src.index(start)
    return standby_src[pos:standby_src.index(end, pos)]


with tempfile.TemporaryDirectory(prefix='display-standby-host-') as tmp:
    tmp_path = Path(tmp)
    (tmp_path / 'standby-state.inc').write_text(section('struct Region {', 'bool mapRegion('))
    (tmp_path / 'standby-irqs.inc').write_text(section('constexpr uint32_t kExtIrqBits', 'void sampleAuditLocked('))
    (tmp_path / 'standby-runtime.inc').write_text(
        section('bool hwOpAborted(', 'uint32_t dcsSettleMsForTag(') +
        section('int panelAborted(', 'int panelSend(') +
        section('bool gateDispCcClocks(', 'bool ungateDispCcClocks(') +
        section('void mdpIntrMaskClearLocked(', 'void vblankApplyHwLocked(') +
        section('extern "C" int sheng_dpu_vblank_register(', 'extern "C" void sheng_dpu_vblank_arm(') +
        section('extern "C" void sheng_ext_vblank_register(', 'extern "C" uint32_t sheng_ext_vblank_count(') +
        section('bool stopScanout(', 'void standbyWorkerThread(') +
        section('bool standbyWaitAwakeSlow()', '} // namespace') +
        section('extern "C" int sheng_display_standby_control(', 'extern "C" int sheng_dpu_vblank_register(') +
        standby_src[standby_src.index('extern "C" unsigned sheng_display_standby_diag_row('):])
    (tmp_path / 'standby-cancel.inc').write_text(
        section('void sampleAuditLocked(', 'bool captureBaselineIfNeeded(') +
        section('bool hwOpAborted(', 'void mdpIntrMaskClearLocked(') +
        section('void restoreDsiVideoRegs(', 'bool executeEnterStandby('))
    external = (PACKAGE / 'ShengExternalDisplay.cpp').read_text()
    (tmp_path / 'ext-isr.inc').write_text(external[external.index('    static void extVblankIsr('):
                                                  external.index('    static void vblankTimerFired(')])
    for compiler, extra_flags, name in (
        ('cc', ['-std=c11'], 'display-standby-host-c'),
        ('c++', ['-x', 'c++', '-std=c++17', '-DSHENG_TEST_STANDBY_RUNTIME', '-I', str(tmp_path)], 'display-standby-host-cxx'),
    ):
        exe = tmp_path / name
        build = subprocess.run(
            [compiler, *extra_flags, '-Wall', '-Wextra', '-Werror', '-O1', '-g',
             '-fsanitize=address,undefined', str(PACKAGE / 'tests/display_standby_host.c'),
             '-o', str(exe)],
            capture_output=True, text=True)
        if build.returncode != 0:
            sys.stderr.write(build.stderr)
            raise SystemExit(f'FAIL: display standby host tests ({compiler} build)')
        res = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
        sys.stderr.write(res.stderr)
        if res.returncode != 0:
            raise SystemExit(f'FAIL: display standby host tests ({compiler} run)')
        print(f'{compiler}: {res.stdout.strip()}')

    # Real production cancel-propagation & post-revocation MMIO suppression host test.
    cancel_driver = tmp_path / 'display_standby_cancel_host.cpp'
    cancel_driver.write_text(r'''
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include "ShengDisplayStandby.h"
#include "ShengPanelPower.h"

static unsigned g_checks = 0;
#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "cancel_host:%d: FAILED: %s\n", __LINE__, #expr); \
        exit(1); \
    } \
    ++g_checks; \
} while (0)

using IOLock = int;
using IOSimpleLock = int;
using IOInterruptState = int;
using IOMemoryMap = void;
using IOBufferMemoryDescriptor = void;
static uint64_t gNowMs = 0;
enum { NSEC_PER_MSEC = 1000000 };
static uint64_t mach_absolute_time(void) { return gNowMs * 1000000ull; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs) { *abs = ns; }
static void absolutetime_to_nanoseconds(uint64_t abs, uint64_t *ns) { *ns = abs; }
static IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *) { return 0; }
static void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *, IOInterruptState) {}
static void IODelay(unsigned) {}
static void cleanDmaLine(const void *) {}
static unsigned gLogCount = 0;
#define IOLog(...) (++gLogCount)
static uint32_t sheng_system_sleeping = 0u;
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) { return 0; }
#include "standby-state.inc"
static constexpr uintptr_t kDispCc = 0x10000, kMdp = 0x20000, kDsi0 = 0x30000, kDsi1 = 0x40000;
static unsigned gRdDispCc, gRdMdp, gRdDsi, gWrDispCc, gWrMdp, gWrDsiTrig, gWrDsiReset, gSleeps;
static std::function<void()> gOnSleep;
static std::function<void(uintptr_t, uint32_t)> gOnRd;
static uint32_t gClkReg = SHENG_DISP_CC_CBCR_ENABLE;
static uint32_t gStatusIntf = SHENG_DISP_INTF_STATUS_ACTIVE;
static uint32_t gDsiIntr = 0u;
static unsigned gWrDsiAny = 0u, gWrDsiResetClr = 0u;
static void IOSleep(unsigned ms) {
    gNowMs += ms;
    ++gSleeps;
    if (gOnSleep) gOnSleep();
}
static uint64_t elapsedUs(uint64_t t0) { return (mach_absolute_time() - t0) / 1000ull; }
static uint32_t rd32(uintptr_t base, uint32_t off) {
    if (gOnRd) gOnRd(base, off);
    if (base == kDispCc) {
        ++gRdDispCc;
        if (off == SHENG_DISP_CC_MDSS_GDSC) return SHENG_DISP_CC_GDSC_PWR_ON;
        if (off == SHENG_DISP_CC_AHB_CBCR || off == SHENG_DISP_CC_MDP_CBCR) return SHENG_DISP_CC_CBCR_ENABLE;
        return gClkReg;
    }
    if (base == kMdp) {
        ++gRdMdp;
        if (off == SHENG_DISP_INTF1_OFF + SHENG_DISP_INTF_STATUS ||
            off == SHENG_DISP_INTF2_OFF + SHENG_DISP_INTF_STATUS) return gStatusIntf;
        return 0u;
    }
    if (base == kDsi0 || base == kDsi1) {
        ++gRdDsi;
        if (off == sheng_dsi_reg_off(SHENG_DSI_XML_STATUS0)) return SHENG_DSI_STATUS0_VID_BUSY;
        if (off == sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL)) return gDsiIntr;
        return 0u;
    }
    return 0u;
}
static void wr32(uintptr_t base, uint32_t off, uint32_t val) {
    if (base == kDispCc) { ++gWrDispCc; gClkReg = val; return; }
    if (base == kMdp) { ++gWrMdp; return; }
    if (base == kDsi0 || base == kDsi1) {
        ++gWrDsiAny;
        if (off == sheng_dsi_reg_off(SHENG_DSI_XML_TRIG_DMA)) ++gWrDsiTrig;
        if (off == sheng_dsi_reg_off(SHENG_DSI_XML_RESET)) {
            if (val) ++gWrDsiReset;
            else ++gWrDsiResetClr;
        }
    }
}
static void vblankSuspend(StandbyState *) {}
static void quiesceIrqsLocked(StandbyState *st) { st->irqRegsAccessible = false; }
static void auditIrqAccess(StandbyState *, bool) {}
#include "standby-cancel.inc"

int main() {
    StandbyState st{};
    int lock = 0, vlock = 0;
    uint32_t dmaBuf[256] = {};
    st.lock = &lock;
    st.vblankLock = &vlock;
    st.dispCc.va = kDispCc;
    st.mdp.va = kMdp;
    st.dsi[0].va = kDsi0;
    st.dsi[1].va = kDsi1;
    st.dmaBuf = dmaBuf;
    st.dmaPa = 0xd0010000ull;
    st.savedCbcrMask = 0x3u;
    st.baselineSaved = true;
    st.savedDsiCtrl[0] = st.savedDsiCtrl[1] = 0x1f7u;
    st.active = true;
    st.state = SHENG_DISP_STATE_AWAKE;
    st.sleepEpoch = 5u;
    st.hwOpEpoch = 5u;
    st.hwOpActive = true;

    // 1. sampleAuditLocked() suppresses ALL DISP_CC/MDP/DSI reads when hwOpActive (R7-M2 re-gating),
    //    hwOpCancelled, or quiesceTimedOut.
    st.state = SHENG_DISP_STATE_ASLEEP;
    st.hwOpActive = true;
    st.hwOpCancelled = false;
    gRdDispCc = gRdMdp = gRdDsi = 0;
    sampleAuditLocked(&st);
    CHECK(gRdDispCc == 0 && gRdMdp == 0 && gRdDsi == 0);
    st.state = SHENG_DISP_STATE_AWAKE;
    st.hwOpActive = false;
    st.hwOpCancelled = true;
    gRdDispCc = gRdMdp = gRdDsi = 0;
    sampleAuditLocked(&st);
    CHECK(gRdDispCc == 0 && gRdMdp == 0 && gRdDsi == 0);
    st.hwOpCancelled = false;
    st.inSystemSleep = true;
    st.quiesceTimedOut = true;
    st.quiesceTimeoutEpoch = 5u;
    sampleAuditLocked(&st);
    CHECK(gRdDispCc == 0 && gRdMdp == 0 && gRdDsi == 0);
    st.quiesceTimedOut = false;
    st.inSystemSleep = false;
    sampleAuditLocked(&st);
    CHECK(gRdDispCc > 0);
    st.hwOpActive = true;

    // 2. panelSend() aborts immediately when cancelled or epoch mismatched -> halts cold-init packet loop.
    uint8_t pkt[4] = {0x53, 0x24, 0x15, 0x80};
    st.hwOpCancelled = true;
    gWrDsiTrig = 0;
    CHECK(panelSend(&st, pkt, 4) == -1 && gWrDsiTrig == 0);
    st.hwOpCancelled = false;
    st.hwOpEpoch = 4u; // stale vs sleepEpoch=5
    CHECK(panelSend(&st, pkt, 4) == -1 && gWrDsiTrig == 0);
    // Simulate multi-packet cold-init loop cancelling after packet 1 (zero further sends).
    st.hwOpEpoch = 5u;
    unsigned sent = 0;
    gOnRd = [&](uintptr_t, uint32_t) {
        if (++sent == 2) st.hwOpCancelled = true;
    };
    int failed = 0;
    for (unsigned i = 0; i < SHENG_NT36532E_PRE_PPS && !failed; ++i) {
        if (panelSend(&st, pkt, 4)) failed = (int)(i + 1);
    }
    gOnRd = nullptr;
    CHECK(failed == 1 && gWrDsiTrig == 0);

    // 3. sendDualDsiPacket() aborts during BLLP poll (no TRIG_DMA) and during CMD_DMA_DONE poll (no timeout log).
    st.hwOpCancelled = false;
    unsigned bllpPolls = 0;
    gOnRd = [&](uintptr_t base, uint32_t off) {
        if (base == kDsi0 && off == sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL) && ++bllpPolls == 3) {
            st.hwOpCancelled = true;
        }
    };
    gWrDsiTrig = 0; gLogCount = 0;
    CHECK(!sendDualDsiPacket(&st, pkt, 4, true, 0x28, 5u) && gWrDsiTrig == 0 && gLogCount == 0);
    gOnRd = nullptr;
    st.hwOpCancelled = false;
    unsigned dmaPolls = 0;
    gOnRd = [&](uintptr_t base, uint32_t off) {
        if (base == kDsi0 && off == sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL) && ++dmaPolls == 4) {
            st.hwOpCancelled = true;
        }
    };
    gWrDsiTrig = 0; gLogCount = 0;
    CHECK(!sendDualDsiPacket(&st, pkt, 4, false, 0x28, 5u) && gWrDsiTrig == 2 && gLogCount == 0 && st.audit.dcs_tx_fail == 0);
    gOnRd = nullptr;
    // 3b. Cancelled-DMA reconcile: dmaBuf MUST NOT be overwritten or re-triggered while dmaCancelledPending==1.
    CHECK(st.dmaCancelledPending == 1u && st.dmaPendingMask == 0x3u);
    publishDisplayQuiescedLocked(&st);
    CHECK(!gDisplayQuiesced && gDisplayHwBusy);
    st.hwOpCancelled = false;
    gDsiIntr = 0u;
    uint8_t pkt2[4] = {0x51, 0xaa, 0x15, 0x80};
    const uint32_t origWord = dmaBuf[0];
    gWrDsiTrig = 0;
    CHECK(!sendDualDsiPacket(&st, pkt2, 4, false, 0x51, 5u));
    CHECK(dmaBuf[0] == origWord && gWrDsiTrig == 0 && st.dmaCancelledPending == 1u);
    // Once hardware asserts CMD_DMA_DONE on both links, reconcile clears pending and sends pkt2.
    gDsiIntr = SHENG_DSI_IRQ_CMD_DMA_DONE;
    CHECK(sendDualDsiPacket(&st, pkt2, 4, false, 0x51, 5u));
    CHECK(dmaBuf[0] != origWord && gWrDsiTrig == 2 && st.dmaCancelledPending == 0u && st.dmaInFlight == 0u);
    gDsiIntr = 0u;
    // M3: SLEEP_OUT (0x11) records 120 ms settling deadline; next command waits out remainder even after cancel.
    gDsiIntr = SHENG_DSI_IRQ_CMD_DMA_DONE;
    gNowMs = 1000u;
    CHECK(sendDualDsiDcsShort(&st, SHENG_MIPI_DCS_EXIT_SLEEP_MODE, false, 5u));
    gNowMs = 1010u; // simulate cancel ~10 ms after SLEEP_OUT
    CHECK(sendDualDsiDcsShort(&st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, false, 5u));
    CHECK(gNowMs >= 1120u); // waited remaining >= 110 ms before issuing DISPLAY_OFF
    st.nextCmdEarliestAbs = 0u;
    gDsiIntr = 0u;
    // M3 combined: SLEEP_OUT DMA cancelled mid-poll -> reconciled in new epoch -> DISPLAY_OFF enforces full 120 ms settle.
    st.hwOpCancelled = false;
    st.dmaPendingSettleMs = 0u;
    unsigned m3Polls = 0;
    gOnRd = [&](uintptr_t base, uint32_t off) {
        if (base == kDsi0 && off == sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL) && ++m3Polls == 3) {
            st.hwOpCancelled = true;
        }
    };
    gNowMs = 2000u;
    CHECK(!sendDualDsiDcsShort(&st, SHENG_MIPI_DCS_EXIT_SLEEP_MODE, false, 5u));
    gOnRd = nullptr;
    CHECK(st.dmaCancelledPending == 1u && st.dmaPendingMask == 0x3u && st.dmaPendingSettleMs == 120u);
    st.sleepEpoch = 6u;
    st.hwOpCancelled = false;
    st.nextCmdEarliestAbs = 0u;
    gDsiIntr = SHENG_DSI_IRQ_CMD_DMA_DONE;
    gNowMs = 2000u;
    CHECK(sendDualDsiDcsShort(&st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, false, 6u));
    CHECK(st.dmaCancelledPending == 0u && st.dmaPendingSettleMs == 0u && gNowMs >= 2120u);
    // M3 reset retirement: retiring a cancelled SLEEP_OUT DMA via dsiSwReset() conservatively applies 120 ms deadline.
    st.dmaPendingMask = 0x3u;
    st.dmaInFlight = 1u;
    st.dmaCancelledPending = 1u;
    st.dmaPendingSettleMs = 120u;
    st.nextCmdEarliestAbs = 0u;
    gNowMs = 3000u;
    dsiSwReset(&st, 0u, 6u);
    CHECK(st.dmaPendingMask == 0x2u && st.dmaPendingSettleMs == 120u);
    dsiSwReset(&st, 1u, 6u);
    CHECK(st.dmaPendingMask == 0u && st.dmaCancelledPending == 0u && st.dmaPendingSettleMs == 0u &&
          st.nextCmdEarliestAbs >= 3120ull * 1000000ull);
    st.sleepEpoch = 5u;
    st.nextCmdEarliestAbs = 0u;
    gDsiIntr = 0u;

    // 4. stopScanout() aborts before TIMING_EN=0 and mid-poll without clearing scanoutActive.
    st.scanoutActive = 1u;
    st.hwOpCancelled = true;
    gWrMdp = 0;
    CHECK(!stopScanout(&st, 40u, -25, 5u) && gWrMdp == 0 && st.scanoutActive == 1u);
    st.hwOpCancelled = false;
    gStatusIntf = SHENG_DISP_INTF_STATUS_ACTIVE;
    unsigned stopSleeps = 0;
    gOnSleep = [&]() { if (++stopSleeps == 2) st.hwOpCancelled = true; };
    CHECK(!stopScanout(&st, 40u, -25, 5u) && stopSleeps == 2 && st.scanoutActive == 1u);
    gOnSleep = nullptr;

    // 5. Partial clock-gate cancellation: clocksGated MUST stay false while clocksGatePartial is true,
    //    is_quiesced() MUST stay false, and zero trailing DISP_CC reads follow cancellation.
    st.scanoutActive = 0u;
    st.panelQuiesced = 1u;
    st.clocksGated = 0u;
    st.clocksGatePartial = 0u;
    st.hwOpCancelled = true;
    gWrDispCc = 0;
    CHECK(!gateDispCcClocks(&st, 5u) && gWrDispCc == 0 && !isClocksGated(&st) && !isClocksGatePartial(&st));
    st.hwOpCancelled = false;
    gClkReg = SHENG_DISP_CC_CBCR_CLK_OFF; // first clock completes, cancel before second clock
    gWrDispCc = 0;
    gOnRd = [&](uintptr_t base, uint32_t) {
        if (base == kDispCc && gWrDispCc == 1) st.hwOpCancelled = true;
    };
    CHECK(!gateDispCcClocks(&st, 5u) && gWrDispCc == 1 && !isClocksGated(&st) && isClocksGatePartial(&st));
    CHECK(!gDisplayQuiesced);
    gOnRd = nullptr;
    // Cancel during !off rollback poll: zero trailing DISP_CC read after break on cancel.
    st.hwOpCancelled = false;
    st.clocksGated = 0u;
    st.clocksGatePartial = 0u;
    gClkReg = SHENG_DISP_CC_CBCR_ENABLE; // never reaches CLK_OFF -> enters rollback
    gWrDispCc = 0;
    unsigned readsAfterCancel = 0;
    unsigned rollbackPolls = 0;
    gOnRd = [&](uintptr_t base, uint32_t) {
        if (base == kDispCc && st.hwOpCancelled) ++readsAfterCancel;
        if (base == kDispCc && gWrDispCc == 2) {
            // Keep branch appearing stopped during rollback so the poll loop runs and cancels.
            gClkReg = SHENG_DISP_CC_CBCR_CLK_OFF;
            if (++rollbackPolls == 2 && !st.hwOpCancelled) st.hwOpCancelled = true;
        }
    };
    CHECK(!gateDispCcClocks(&st, 5u) && readsAfterCancel == 0u && !isClocksGated(&st) && isClocksGatePartial(&st));
    gOnRd = nullptr;
    // Full ungate clears both flags only when every branch confirms running.
    st.hwOpCancelled = true;
    gWrDispCc = 0;
    CHECK(!ungateDispCcClocks(&st, 5u) && gWrDispCc == 0 && !isClocksGated(&st) && isClocksGatePartial(&st));
    st.hwOpCancelled = false;
    gClkReg = SHENG_DISP_CC_CBCR_CLK_OFF; // stays off; cancel during poll
    gWrDispCc = 0;
    unsigned ungateReadsAfterCancel = 0;
    gOnRd = [&](uintptr_t base, uint32_t) {
        if (base == kDispCc && st.hwOpCancelled) ++ungateReadsAfterCancel;
        if (base == kDispCc && gWrDispCc == 1 && !st.hwOpCancelled) st.hwOpCancelled = true;
    };
    CHECK(!ungateDispCcClocks(&st, 5u) && gWrDispCc == 1 && ungateReadsAfterCancel == 0u && !isClocksGated(&st) && isClocksGatePartial(&st));
    gOnRd = nullptr;

    // 6. dsiSwReset(), restoreDsiVideoRegs(), setupDsiLpCmd(), and rollbackExit() honor abort.
    st.baselineSaved = true;
    st.hwOpCancelled = true;
    gWrDsiReset = 0; gWrDsiResetClr = 0; gWrDsiAny = 0;
    dsiSwReset(&st, 0u, 5u);
    restoreDsiVideoRegs(&st, 5u);
    setupDsiLpCmd(&st, 5u);
    CHECK(gWrDsiReset == 0 && gWrDsiAny == 0);
    // Cancel mid-dsiSwReset 5 ms pulse -> no post-revocation RESET=0 write, dmaPendingMask and dsiResetPendingMask stay set,
    // and next authorized prepareRecovery() completes the pending reset before LP setup / DMA.
    st.hwOpCancelled = false;
    st.dmaPendingMask = 0x1u;
    st.dmaCancelledPending = 1u;
    st.dsiResetPendingMask = 0u;
    st.clocksGated = 0u;
    st.clocksGatePartial = 0u;
    st.scanoutActive = 0u;
    gWrDsiReset = 0; gWrDsiResetClr = 0;
    gOnSleep = [&]() { st.hwOpCancelled = true; };
    dsiSwReset(&st, 0u, 5u);
    gOnSleep = nullptr;
    CHECK(gWrDsiReset == 1 && gWrDsiResetClr == 0 && st.dmaPendingMask == 0x1u &&
          st.dmaCancelledPending == 1u && st.dsiResetPendingMask == 0x1u);
    // While dsiResetPendingMask is set, setupDsiLpCmd and sendDualDsiPacket refuse to touch the link.
    st.hwOpCancelled = false;
    gWrDsiAny = 0; gWrDsiTrig = 0;
    setupDsiLpCmd(&st, 5u);
    CHECK(gWrDsiAny == 0 && !sendDualDsiPacket(&st, pkt, 4, false, 0x51, 5u) && gWrDsiTrig == 0);
    // Next authorized prepareRecovery() completes the pending reset and clears both masks.
    gWrDsiReset = 0; gWrDsiResetClr = 0;
    CHECK(prepareRecovery(&st, 5u) && gWrDsiReset == 1 && gWrDsiResetClr == 1 &&
          st.dsiResetPendingMask == 0u && st.dmaPendingMask == 0u && st.dmaCancelledPending == 0u);
    st.hwOpCancelled = true;
    st.panelQuiesced = 0u;
    CHECK(!rollbackExit(&st, 5u) && st.panelQuiesced == 0u && gWrDsiReset == 1);
    st.hwOpCancelled = false;
    unsigned rbSleeps = 0;
    gWrDsiReset = 0;
    gOnRd = [&](uintptr_t base, uint32_t off) {
        if (base == kDsi0 && off == sheng_dsi_reg_off(SHENG_DSI_XML_INTR_CTRL)) st.hwOpCancelled = true;
    };
    gOnSleep = [&]() { ++rbSleeps; };
    CHECK(!rollbackExit(&st, 5u) && rbSleeps == 0 && st.panelQuiesced == 0u && gWrDsiReset == 0);
    gOnRd = nullptr; gOnSleep = nullptr;

    printf("display_standby_cancel_host: %u checks PASS\n", g_checks);
    return 0;
}
''')
    cancel_exe = tmp_path / 'display-standby-cancel-cxx'
    cbuild = subprocess.run(
        ['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1', '-g',
         '-fsanitize=address,undefined', '-I', str(tmp_path), '-I', str(PACKAGE),
         str(cancel_driver), '-o', str(cancel_exe)],
        capture_output=True, text=True)
    if cbuild.returncode != 0:
        sys.stderr.write(cbuild.stderr)
        raise SystemExit('FAIL: display standby cancel host tests (build)')
    cres = subprocess.run([str(cancel_exe)], capture_output=True, text=True, timeout=30)
    sys.stderr.write(cres.stderr)
    if cres.returncode != 0:
        raise SystemExit('FAIL: display standby cancel host tests (run)')
    print(f'cancel: {cres.stdout.strip()}')

# Verify AppleARMBacklight.cpp Stage 1A KTZ8866 BL_EN bit-6 gating wiring and safety invariants.
bl_src = (PACKAGE / 'AppleARMBacklight.cpp').read_text()
for marker in ('ShengDisplayStandby.h', 'SHENG_KTZ8866_REG_BL_EN', 'SHENG_KTZ8866_BL_EN_BIT',
               'StepReadBlEn', 'StepWriteBlEnPre', 'StepWriteBlEnPost',
               'backlight-bl-en', 'sheng_ktz8866_bl_en_value', 'native_backlight_bl_en'):
    if marker not in bl_src:
        raise SystemExit(f'FAIL: AppleARMBacklight.cpp missing {marker!r}')
for forbidden in ('0x09', 'LCD_BIAS'):
    if forbidden in bl_src:
        raise SystemExit(f'FAIL: AppleARMBacklight.cpp must NOT touch LCD_BIAS ({forbidden!r})')

# Verify ShengDisplayStandby.cpp Stage 1C/1D wiring and TDDI safety invariants.
for marker in ('disp-standby', 'SHENG_DISP_MODE_AUDIT', 'sheng_disp_mmio_clocks_ready',
               'sheng_display_standby_probe', 'sheng_display_standby_diag_row',
               'sheng_display_standby_control', 'sheng_display_standby_notify',
               'sheng_display_standby_wait_awake', 'sheng_display_standby_sleep_quiesce',
               'sheng_display_standby_wake_async', 'sheng_disp_dma_pa_valid',
               'SHENG_MIPI_DCS_SET_DISPLAY_OFF', 'SHENG_MIPI_DCS_ENTER_SLEEP_MODE',
               'SHENG_MIPI_DCS_EXIT_SLEEP_MODE', 'SHENG_MIPI_DCS_SET_DISPLAY_ON',
               'sheng_touch_post_display_wake', 'gStandbyWaitNeeded'):
    if marker not in standby_src:
        raise SystemExit(f'FAIL: ShengDisplayStandby.cpp missing {marker!r}')
for forbidden in ('TLMM_BASE', '0x09', 'LCD_BIAS'):
    if forbidden in standby_src:
        raise SystemExit(f'FAIL: ShengDisplayStandby.cpp must NOT touch TDDI reset/bias ({forbidden!r})')

# Every error return in executeEnterStandby() after vblankSuspend(st) must restore DSI video regs and call vblankResume(st),
# otherwise a failed DCS 0x28/0x10 or INTF stop leaves [disp vblank] permanently stuck at susp=1.
enter_start = standby_src.index('bool executeEnterStandby(')
enter_end = standby_src.index('bool executeExitStandby(', enter_start)
enter_body = standby_src[enter_start:enter_end]
suspend_at = enter_body.index('vblankSuspend(st);')
after_suspend = enter_body[suspend_at:]
ret_positions = []
pos = 0
while True:
    idx = after_suspend.find('return false;', pos)
    if idx < 0:
        break
    ret_positions.append(idx)
    pos = idx + 1
if len(ret_positions) < 3:
    raise SystemExit(f'FAIL: expected >= 3 error returns after vblankSuspend(st), found {len(ret_positions)}')
for idx in ret_positions:
    window = after_suspend[max(0, idx - 260):idx]
    if window.endswith(('if (aborted || checkAbort()) ', 'if (checkAbort()) ')) or \
       'if (!sleepInterruptibleMs(' in window or 'if (checkAbort()) {' in window:
        if 'if (abortedOut) *abortedOut = true;' not in enter_body:
            raise SystemExit('FAIL: executeEnterStandby() abort return must set *abortedOut = true')
        continue
    if 'vblankResume(st);' not in window:
        raise SystemExit(f'FAIL: executeEnterStandby() error return missing vblankResume(st): {window!r}')
    if 'restoreDsiVideoRegs(st, opEpoch);' not in window:
        raise SystemExit(f'FAIL: executeEnterStandby() error return missing restoreDsiVideoRegs(st, opEpoch): {window!r}')

# The worker captures the system sleep target before unlocking for the transition.
if 'bool forSystemSleep,' not in enter_body or 'sheng_panel_power_wanted(forSystemSleep ? 1 : 0)' not in enter_body:
    raise SystemExit('FAIL: executeEnterStandby() must use the captured system sleep target for panel bias cut')
if 'st->inSystemSleep' in enter_body or 'isInSystemSleep(' in enter_body:
    raise SystemExit('FAIL: standby entry must not read inSystemSleep unlocked')
if '__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE)' not in standby_src:
    raise SystemExit('FAIL: standbyWorkerThread() must include sheng_system_sleeping when deciding system-sleep bias cut')
# Panel cold-init failure on wake must not send SLEEP_OUT/DISPLAY_ON and must use sheng_disp_standby_after_exit_r9().
exit_start = standby_src.index('bool executeExitStandby(')
exit_end = standby_src.index('void standbyWorkerThread(', exit_start)
exit_body = standby_src[exit_start:exit_end]
for marker in ('sheng_panel_power_needs_init()', 'if (!panelInitFailed) {', 'if ((panelInitFailed || !ok) && !finalRestore)'):
    if marker not in exit_body:
        raise SystemExit(f'FAIL: executeExitStandby() missing panel-init failure guard {marker!r}')
if 'sheng_disp_standby_after_exit_r9(' not in standby_src:
    raise SystemExit('FAIL: standbyWorkerThread() must use sheng_disp_standby_after_exit_r9() for wake failure recovery')

# standbyWaitAwakeSlow() must NEVER clear st->inSystemSleep (a late lockscreen frame must skip DPU MMIO, not cancel sleep),
# and sleep_quiesce() must arm gStandbyWaitNeeded so wait_awake() fast-path cannot bypass it.
wait_start = standby_src.index('bool standbyWaitAwakeSlow()')
wait_end = standby_src.index('extern "C" void sheng_display_standby_probe(', wait_start)
wait_body = standby_src[wait_start:wait_end]
if 'st->inSystemSleep = false;' in wait_body or 'setInSystemSleep(st, false)' in wait_body:
    raise SystemExit('FAIL: standbyWaitAwakeSlow() must never clear st->inSystemSleep')
if 'SHENG_DISP_WAIT_SKIP_FLIP' not in wait_body:
    raise SystemExit('FAIL: standbyWaitAwakeSlow() must return false on SHENG_DISP_WAIT_SKIP_FLIP')
quiesce_start = standby_src.index('extern "C" void sheng_display_standby_sleep_quiesce(')
quiesce_end = standby_src.index('extern "C" void sheng_display_standby_wake_async(', quiesce_start)
quiesce_body = standby_src[quiesce_start:quiesce_end]
if '__atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);' not in quiesce_body:
    raise SystemExit('FAIL: sheng_display_standby_sleep_quiesce() must arm gStandbyWaitNeeded')
# notify(true) must arm gStandbyWaitNeeded immediately so a flip calling wait_awake() during the 500 ms debounce
# cancels wantOff instead of letting the worker blank an actively flipping display.
notify_start = standby_src.index('extern "C" void sheng_display_standby_notify(')
notify_end = standby_src.index('extern "C" bool sheng_display_standby_wait_awake(', notify_start)
notify_body = standby_src[notify_start:notify_end]
if '__atomic_store_n(&gStandbyWaitNeeded, 1u, __ATOMIC_RELEASE);' not in notify_body:
    raise SystemExit('FAIL: sheng_display_standby_notify(true) must arm gStandbyWaitNeeded during debounce')
if 'syncMmioReadyLocked(st, isAuditMmioReady(st))' not in notify_body:
    raise SystemExit('FAIL: sheng_display_standby_notify(false) must clear gStandbyWaitNeeded when awake')
# Verify BootDiagExport.c, LegacyDisplayProbe.cpp, ShengSleep.cpp, TouchProbe.cpp, and builder wiring.
export_src = (PACKAGE / 'BootDiagExport.c').read_text()
for marker in ('unixnu_panel_off_park', 'sheng_cpufreq_panel_off_park_control',
               'unixnu_disp_standby', 'sheng_display_standby_control',
               'native_backlight_bl_en', 'sheng_display_standby_diag_row'):
    if marker not in export_src:
        raise SystemExit(f'FAIL: BootDiagExport.c missing {marker!r}')
for sysctl_name in ('unixnu_panel_off_park', 'unixnu_disp_standby'):
    if f'{sysctl_name}, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,' not in export_src:
        raise SystemExit(f'FAIL: kern.{sysctl_name} must be root-only RW (no CTLFLAG_ANYBODY)')

probe_src = (PACKAGE / 'LegacyDisplayProbe.cpp').read_text()
if 'sheng_display_standby_probe' not in probe_src:
    raise SystemExit('FAIL: LegacyDisplayProbe.cpp missing sheng_display_standby_probe')

sleep_src = (PACKAGE / 'ShengSleep.cpp').read_text()
for marker in ('sheng_display_standby_sleep_quiesce', 'sheng_display_standby_wake_async'):
    if marker not in sleep_src:
        raise SystemExit(f'FAIL: ShengSleep.cpp missing {marker!r}')

touch_src = (PACKAGE / 'TouchProbe.cpp').read_text()
if 'sheng_touch_post_display_wake' not in touch_src:
    raise SystemExit('FAIL: TouchProbe.cpp missing sheng_touch_post_display_wake')

builder_src = (ROOT / 'scripts/build-gop-legacy-display-27.py').read_text()
for marker in ("'ShengDisplayStandby'", "'ShengDisplayStandby.cpp'", "'ShengDisplayStandby.h'"):
    if marker not in builder_src:
        raise SystemExit(f'FAIL: build-gop-legacy-display-27.py missing {marker}')

# R6/R7 wiring checks for sheng_display_standby_mmio_ready() and hardware safety
def require(cond, msg):
    if not cond:
        raise SystemExit(f'FAIL: {msg}')

mmio_fn = standby_src[standby_src.index('extern "C" bool sheng_display_standby_mmio_ready(void)'):standby_src.index('extern "C" void sheng_display_standby_sleep_quiesce(void)')]
require('IOLockLock' not in mmio_fn and 'IOSleep' not in mmio_fn and 'wantOff' not in mmio_fn, 'mmio_ready must be lock-free and side-effect-free')
require('sheng_disp_dpu_mmio_hw_ready(' in standby_src, 'sampleAuditLocked must include MDP CBCR in mmio_ready')
require('if (!ungateDispCcClocks(st, opEpoch)) {\n        return false;' in standby_src, 'executeExitStandby must stop on ungate failure')
worker_fn = standby_src[standby_src.index('void standbyWorkerThread('):standby_src.index('bool standbyWaitAwakeSlow()')]
exit_fn = standby_src[standby_src.index('bool executeExitStandby('):standby_src.index('void standbyWorkerThread(')]
wait_fast_fn = standby_src[standby_src.index('extern "C" bool sheng_display_standby_wait_awake(void)'):standby_src.index('extern "C" bool sheng_display_standby_mmio_ready(void)')]
probe_fn = standby_src[standby_src.index('extern "C" void sheng_display_standby_probe(void)'):standby_src.index('extern "C" int sheng_display_standby_control(')]
require(re.search(r'sheng_disp_standby_after_exit_r9\(\s*action, ok \? 1 : 0, sheng_panel_power_needs_init\(\), isClocksOffOrPartial\(st\) \? 1 : 0,\s*rollbackConfirmed \? 1 : 0, st->audit\.consec_timeouts\);', worker_fn) is not None, 'standbyWorkerThread must call sheng_disp_standby_after_exit_r9 with clocksOffOrPartial and rollbackConfirmed')
require('st->state = er.next_state;' in worker_fn and
        'syncMmioReadyLocked(st, skipAudit ? false : isAuditMmioReady(st));' in worker_fn.split('st->state = er.next_state;')[1],
        'worker must publish the shared readiness decision after exit')
require('st->mode, st->state, st->wantOff ? 1 : 0, sysSleeping ? 1 : 0, st->audit.consec_timeouts' in worker_fn,
        'worker must re-evaluate both sleep targets')
require('recovering = st->state == SHENG_DISP_STATE_RECOVERY_PENDING;' in worker_fn and
        'executeEnterStandby(st, recovering, action == SHENG_DISP_ACTION_ENTER_CLKGATE,' in worker_fn and
        'if (!prepareRecovery(st, opEpoch) || checkAbort() || !rollbackExit(st, opEpoch))' in enter_body and
        '(recovering || needsRecovery) ? SHENG_DISP_STATE_RECOVERY_PENDING' in worker_fn,
        'failed recovery stop must stay protected')
stop = section('bool stopScanout(', 'bool prepareRecovery(')
prepare = section('bool prepareRecovery(', 'bool rollbackExit(')
rollback = section('bool rollbackExit(', 'bool executeEnterStandby(')
for i in (1, 2):
    require(f'SHENG_DISP_INTF{i}_OFF + SHENG_DISP_INTF_TIMING_EN, 0u' in stop and
            f'SHENG_DISP_INTF{i}_OFF + SHENG_DISP_INTF_STATUS' in stop, 'must disable and poll both INTFs')
require('if (((s1 | s2) & SHENG_DISP_INTF_STATUS_ACTIVE) == 0u) {' in stop and
        standby_src.count('setScanoutActive(st, false);') == 1 and 'setScanoutActive(st, false);' in stop,
        'only a verified dual stop may clear scanout')
require(prepare.index('sheng_disp_dpu_mmio_hw_ready(') < prepare.index('if (isScanoutActive(st))') <
        prepare.index('if (!stopScanout(st, 40u, -25, opEpoch)) return false;') and
        exit_fn.index('if (!prepareRecovery(st, opEpoch)) {') < exit_fn.index('setupDsiLpCmd(st, opEpoch);'),
        'audit clocks and stop active scanout before DSI recovery')
early, late = exit_fn.split('if (!intfStarted)')
for branch in (early.split('if ((panelInitFailed || !ok) && !finalRestore)')[1], late.split('if (!finalRestore && !checkAbort())')[1]):
    require('*rollbackConfirmedOut = rollbackExit(st, opEpoch);' in branch.split('return false;')[0],
            'each rollback branch must propagate the checked result')
require(not re.search(r'sheng_disp_exit_rollback_confirmed\s*\(\s*(1|true)', standby_src),
        'no assumed stop in rollback confirmation')
checks = ['!isScanoutActive(st) || stopScanout(st, 40u, -25, opEpoch)', 'if (!intfStopped)',
          'const bool offOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_SET_DISPLAY_OFF, false, opEpoch);', 'sleepInterruptibleMs(st, opEpoch, 50u)',
          'const bool slpOk = sendDualDsiDcsShort(st, SHENG_MIPI_DCS_ENTER_SLEEP_MODE, false, opEpoch);', 'sleepInterruptibleMs(st, opEpoch, 120u)',
          'const bool panelQuiescedOk = offOk && slpOk;', 'setPanelQuiesced(st, panelQuiescedOk);',
          'sheng_disp_exit_rollback_confirmed(intfStopped, panelQuiescedOk)']
positions = [rollback.index(check) for check in checks]
require(positions == sorted(positions), 'both rollback paths require verified stop and ordered DCS results')
require('sheng_disp_sleep_quiesce_can_power_off(st->state, isScanoutActive(st) ? 1 : 0, isPanelQuiesced(st) ? 1 : 0)' in quiesce_body and
        'setInSystemSleep(st, true);' in quiesce_body and '__atomic_store_n(&gMmioReady, 0u, __ATOMIC_RELEASE);' in quiesce_body,
        'sleep_quiesce must guard bias cut and gating')
require('__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE) == kDispInitReady' in wait_fast_fn and
        '__atomic_load_n(&gMmioReady, __ATOMIC_ACQUIRE) != 0u' in wait_fast_fn,
        'wait fast path must be protected during probe')
alloc = probe_fn.split('IOMallocData(sizeof(StandbyState))', 1)[1].split('bzero(st,', 1)[0]
require('if (!st) {' in alloc and all(f'__atomic_store_n(&{key}, {val}, __ATOMIC_RELEASE);' in alloc.split('return;')[0]
        for key, val in [('gInitState', 'kDispInitFailed'), ('gMmioReady', '0u'), ('gStandbyWaitNeeded', '1u')]),
        'state allocation failure must fail closed')
require(probe_fn.index('dpLevel < 3u) return;') < probe_fn.index('__atomic_exchange_n(&claimed,') <
        probe_fn.index('__atomic_store_n(&gMmioReady, 0u,') < probe_fn.index('__atomic_store_n(&gStandbyWaitNeeded, 1u,') <
        probe_fn.index('__atomic_store_n(&gInitState, kDispInitInitializing, __ATOMIC_RELEASE)'),
        'only the requested probe owner may arm both guards before publishing initialization')
require(probe_fn.index('kDispInitInitializing') < probe_fn.index('IOMallocData(') < probe_fn.index('sampleAuditLocked(st);')
        < probe_fn.rindex('__atomic_store_n(&gState, st,') < probe_fn.index('kDispInitReady') < probe_fn.index('syncMmioReadyLocked('),
        'protect initialization through state publication')
require('sheng_disp_allow_null_state(__atomic_load_n(&gInitState, __ATOMIC_ACQUIRE))' in wait_body,
        'null-state wait must only allow legacy pass-through')
sync = section('inline bool syncMmioReadyLocked(', 'bool mapRegion(')
for key, field in [('gMmioReady', 'mmio_ready'), ('gStandbyWaitNeeded', 'wait_needed')]:
    require(f'__atomic_store_n(&{key}, rs.{field}, __ATOMIC_RELEASE);' in sync, f'publish {key} from shared decision')
require('const bool canFlip = syncMmioReadyLocked(' in wait_body and 'const bool ready = syncMmioReadyLocked(' in wait_body,
        'waiting and PROCEED paths must honor the same readiness predicate')
require('sheng_disp_cbcr_is_running(rd32(cc, rreg))' in standby_src and 'sheng_disp_cbcr_is_running(rd32(cc, reg))' in standby_src,
        'gate rollback and ungate must verify running clocks')
require('__atomic_load_n(&st->clocksGated, __ATOMIC_ACQUIRE)' in standby_src and 'st->clocksGated =' not in standby_src,
        'clocksGated must only be accessed atomically')
require('st->inSystemSleep =' not in standby_src and 'st->hwOpActive =' not in standby_src,
        'inSystemSleep and hwOpActive must only be written via atomic helpers')
ctrl_fn = section('extern "C" int sheng_display_standby_control(', 'extern "C" void sheng_display_standby_notify(')
require('sheng_disp_fault_reset_plan(' in ctrl_fn and 'st->state = fr.next_state;' in ctrl_fn and
        'syncMmioReadyLocked(' in ctrl_fn, 'apply fault reset at all modes')
wake_fn = section('extern "C" void sheng_display_standby_wake_async(', 'extern "C" int sheng_dpu_vblank_register(')
require('!st->active' in wake_fn and '!st->workerStarted) return;' not in wake_fn and 'syncMmioReadyLocked(' in wake_fn,
        'wake_async must resync even on no-worker audited instances')
no_worker = wait_body.split('if (!st->workerStarted)')[1].split('uint64_t timeoutAbs')[0]
require(no_worker.index('if (isInSystemSleep(st))') < no_worker.index('sampleAuditLocked(st);') <
        no_worker.index('const bool ok = syncMmioReadyLocked('), 'check sleep before no-worker audit')
require('bool sheng_display_standby_mmio_ready(void) __attribute__((weak_import));' in
        (PACKAGE / 'ShengDisplayStandby.h').read_text(), 'preserve weak MMIO accessor')
require(mmio_fn.count('__atomic_load_n(') == 2 and '__atomic_store' not in mmio_fn and 'rd32(' not in mmio_fn,
        'MMIO query must remain a pure atomic read')
require('if (!recovering && !st->baselineSaved) {' in worker_fn and
        'st->state = SHENG_DISP_STATE_AWAKE;' in worker_fn.split('if (!recovering && !st->baselineSaved) {')[1].split('} else {')[0],
        'first-entry cancel before baselineSaved must return to AWAKE')
require('if (st->sleepReplaceInFlight || st->wakeLayoutInvalidatePending ||' in worker_fn,
        'worker must stay parked while wake layout invalidation is pending')
require('st->wakeLayoutInvalidateOwnerGen = 0u;' not in worker_fn and
        'if (st->wakeLayoutInvalidateOwnerGen == 0u)' in worker_fn,
        'worker EXIT completion must never clear wakeLayoutInvalidateOwnerGen owned by wake_async')
require('nullStateLock();' in quiesce_body and 'nullStateUnlock();' in quiesce_body and
        'nullStateLock();' in wake_fn and 'nullStateUnlock();' in wake_fn,
        'null-state OFF sleep_quiesce and wake_async must serialize transitions with nullStateLock')
require(wake_fn.index('thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));') <
        wake_fn.index('native_legacy_display_note_system_wake_recovery(notifyWakeGen,'),
        'wake_async must wake standbyWorkerThread BEFORE calling native_legacy_display_note_system_wake_recovery')
print('PASS: display standby, KTZ8866 BL_EN, bounded recovery, initialization and MMIO readiness wiring')
