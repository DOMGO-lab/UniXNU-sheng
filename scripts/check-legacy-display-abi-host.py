#!/usr/bin/env python3
"""Check the display ABI generator, generated header and external swap hooks without an IPSW."""
import json
from pathlib import Path
import runpy
import shutil
import struct
import subprocess
import tempfile
from textwrap import dedent
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BUILDER = (HERE / 'build-gop-legacy-display-27.py').read_text()
EXTERNAL = (ROOT / 'package/ShengExternalDisplay.cpp').read_text()
PROPERTIES = '__ZN25IOMobileFramebufferLegacy13setPropertiesEP8OSObject'
CLEANUP = '__ZN25IOMobileFramebufferLegacy25clear_up_swap_queue_gatedEv'


def section(source, start, end):
    begin = source.index(start)
    return source[begin:source.index(end, begin)]


def generate(build, out, overrides=None):
    path = HERE / f'legacy-display-{build}.json'
    abi = json.loads(path.read_text())
    abi['bindings'].update(overrides or {})
    # Execute only the production header and support emitters, without starting the archive build.
    support = out / 'support.cpp'
    env = dict(abi=abi, ABI_PATH=path, MACOS=build == '26C5035r', struct=struct, support=support)
    exec(section(BUILDER, 'BASE = abi.get', "(OUT / 'OriginalLegacyFramebufferABI.h')"), env)
    exec(section(BUILDER, 'support.write_text(', 'compile_cpp(support,'), env)
    header = env['header']
    stubs = support.read_text().partition('// Fixture omits planar IOSurface getters')[2]
    assert f'#define NATIVE_LEGACY_HAS_PLANAR_IOSURFACE {int(not stubs)}\n' in header
    assert bool(stubs) == (build == '24A446')
    if stubs:
        assert all(symbol[1:] + '(' in stubs for symbol in env['PLANAR_BINDINGS'])
    return env, stubs


def regenerate(mac, ipad):
    gen = runpy.run_path(str(HERE / 'gen-board-abi.py'))
    abi, slots = mac['abi'], mac['slots']
    # Replay the reviewed oracle and family roles. The three v2 slots must be
    # rediscovered from the actual declarations, independent of those roles.
    oracle = {abi['methods'][label]: f'{len(method)}{method}E'
              for label, (method, _) in gen['LEGACY_MACOS'].items()}
    family = {label: abi['methods'][label] for label in gen['LEGACY_MACOS_FAMILY']}
    result = gen['legacy_declarations'](ipad['abi'], slots, [d for _, d in slots],
                                        mac['PURE_TARGET'], mac['BASE'], oracle, family)
    for field, actual in zip(('methods', 'prototypes', 'names'), result):
        assert actual == abi[field], (field, [k for k in actual.keys() | abi[field].keys()
                                              if actual.get(k) != abi[field].get(k)])
    assert slots[100] == (0xfffffe000ac2baec, 0x7c85)
    assert slots[471] == (0xfffffe000ac26dbc, 0xa117)
    originals = {PROPERTIES: slots[100][0], CLEANUP: slots[471][0]}
    kc = SimpleNamespace(symbol=lambda entry, name: originals[name])
    assert gen['legacy_original_bindings'](kc, 'family', slots) == {k: abi['bindings'][k] for k in originals}
    print(f"PASS: regenerated {len(result[0])} methods, {len(result[2])} names and both original bindings")


def check_hooks(out, mac, stubs):
    # Compile the exact guarded overrides. Timings queries must leave both timers
    # and the swap intact. Canceled CTL_1 submissions retain their slot.
    hooks = section(EXTERNAL, '#if defined(NATIVE_LEGACY_MACOS)', '    IOReturn collectCompletionReports(')
    defines = '\n'.join(line for line in mac['header'].splitlines() if line.startswith('#define NATIVE_LEGACY_'))
    code = '''
#include <cassert>
#include <cstdint>
struct OSObject {};
struct Timer { unsigned cancels = 0; void cancelTimeout() { ++cancels; } };
struct IOMobileFramebufferLegacy {
    virtual bool are_timings_enabled() const = 0;
    virtual void clear_up_swap_queue_gated();
    virtual int setProperties(OSObject *) { return 17; }
};
struct External : IOMobileFramebufferLegacy {
    Timer fence, latch;
    Timer *fenceTimer = &fence, *latchTimer = &latch;
    void *fenceFor = this, *latchRequest = this, *directRetryFor = this;
    int pendingSlot = 2, fenceTarget = 3, fenceSince = 4;
    bool fenceCaptured = true, transferred = true, validated = true, latchArmed = true;
    bool blankNeeded = false, stopPending = false, sinkPowerOnNeeded = false;
    unsigned cleanups = 0;
    void clearValidated() { validated = false; }
''' + hooks + '''
};
void IOMobileFramebufferLegacy::clear_up_swap_queue_gated() {
    auto &d = *static_cast<External *>(this);
    assert(!d.transferred && !d.validated && !d.latchRequest && d.pendingSlot == (d.latchArmed ? 2 : -1));
    assert(!d.fenceFor && !d.fenceTarget && !d.fenceSince && !d.fenceCaptured && !d.directRetryFor);
    assert(d.fence.cancels == d.cleanups + 1);
    ++d.cleanups;
}
int main() {
    External d;
    IOMobileFramebufferLegacy &base = d;
    assert(!base.are_timings_enabled() && base.setProperties(nullptr) == 17);
    assert(d.transferred && d.validated && d.fenceFor && d.latchRequest && d.pendingSlot == 2);
    assert(!d.fence.cancels && !d.latch.cancels && !d.cleanups);
    base.clear_up_swap_queue_gated();
    assert(d.cleanups == 1 && d.latchArmed && d.pendingSlot == 2 && d.latch.cancels == 0u);
    d.latchArmed = false;
    d.pendingSlot = -1;
    d.sinkPowerOnNeeded = true;
    base.clear_up_swap_queue_gated();
    assert(d.cleanups == 2 && d.latch.cancels == 0u);
    d.sinkPowerOnNeeded = false;
    base.clear_up_swap_queue_gated();
    assert(d.cleanups == 3 && d.latch.cancels == 1u);
}
'''
    exe = out / 'hooks'
    # Also exercise the real strong fallbacks from the iPadOS support emitter.
    fallback = '#include <cstdint>\nstruct OSObject {};\n' + stubs[stubs.index('extern "C"'):] + '''
int main() {
    return native_legacy_surface_plane_offset(nullptr, 0) != 0 ||
           native_legacy_surface_copy_value(nullptr, nullptr, nullptr) != nullptr;
}
'''
    for source in (defines + '\n' + code, fallback):
        subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1', '-g',
                        '-fsanitize=address,undefined', '-x', 'c++', '-', '-o', exe],
                       input=source, text=True, check=True)
        subprocess.run([exe], check=True)
    print('PASS: external timing, swap cleanup and planar IOSurface fallbacks (ASan/UBSan)')


def check_external_flips(out, mac, gop):
    backend = (ROOT / 'package/ShengDpu9Backend.cpp').read_text()
    constants = [line for line in mac['header'].splitlines()
                 if line.startswith(('#define NATIVE_LEGACY_', 'static constexpr unsigned kRequestRect0=',
                                     'static constexpr unsigned kLegacyCurrentSwap=', 'static constexpr unsigned kRequestDropReasons=',
                                     'static constexpr unsigned kLegacySwapInfoTime='))]
    (out / 'external-helpers.inc').write_text('\n'.join(constants) + '\n' +
        section(EXTERNAL, 'constexpr uint64_t kExtColorID', '// [0]=conn') +
        section(EXTERNAL, 'inline bool extIsBgra(', '// Explicit PoC') +
        section(backend, 'constexpr unsigned kUbwcMaxEntries', 'uint32_t gUbwcEntryCount') +
        section(backend, '#ifndef SHENG_DPU9_HOST_TEST\nbool native_dpu_retain_ubwc_companion(', 'void sheng_dpu9_backend_probe(') +
        section(backend, 'void native_dpu_set_scanout_slot(', 'bool native_adreno_note_ubwc_surface('))
    (out / 'external-swaps.inc').write_text(
        section(EXTERNAL, '    struct DirectSlot {', '    bool logicalPM;') +
        section(EXTERNAL, '    static constexpr unsigned kValidatedCap', '    const OriginalLegacySwapRequest *fenceFor;') +
        section(EXTERNAL, '    bool isValidated(', '    bool vsyncWanted(') +
        section(EXTERNAL, '    static void retireDirectSlot(', '    bool publishIoavProperties(') +
        section(EXTERNAL, '    bool publishEdidProperties(', '    void publishChildEdid(') +
        section(EXTERNAL, '    bool fallbackRetryNeeded() const {', '    bool gpuWrote(') +
        section(EXTERNAL, '    static void fenceTimerFired(', '    bool dispClockReady(') +
        section(EXTERNAL, '    static void recoverScanout()', '    void free() override') +
        section(EXTERNAL, '    void kickOnce()', '    void announcePowered(') +
        section(EXTERNAL, '    void handleHotplugOnGate(', '    void publishBaselineLimits(') +
        section(EXTERNAL, '    bool getRefreshAttributes(', '    IOReturn setPowerState(') +
        section(EXTERNAL, '    IOReturn getDigitalModeBlock(', '#endif') +
        section(EXTERNAL, '    IOReturn setDigitalOutMode(', '    void kickSwapQueue()') +
        section(EXTERNAL, '#if defined(NATIVE_LEGACY_MACOS)', '    IOReturn doSwapInfoNotify('))
    exe = out / 'external-flips'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-Wno-address',
                    '-Wno-pointer-bool-conversion', '-Wno-tautological-pointer-compare', '-O1', '-g',
                    '-fsanitize=address,undefined', '-I', out, '-I', gop,
                    ROOT / 'package/tests/sheng_external_display_host.cpp', '-o', exe], check=True)
    subprocess.run([exe], check=True)
    # R10-B1, R11-m1, R11-m2 & R8-M1 lifecycle wiring checks on production start()/shutdownDisplay()/setPowerOnGate()/dispClockReady().
    sd = section(EXTERNAL, '    void shutdownDisplay()', 'public:')
    assert sd.index('if (logicalPM) PMstop();') < sd.index('loop->runAction(') < sd.index('self->logicalPM = false;'), 'PMstop must drain before detaching timers and logicalPM=false must run inside gate'
    assert 'd->sinkPower = self->sinkPowerTimer; self->sinkPowerTimer = nullptr;' in sd and 'removeEventSource(detached.sinkPower)' in sd, 'timers must be detached under gate before release'
    st_fn = section(EXTERNAL, '    bool start(IOService *provider)', '    void registerService(')
    assert st_fn.index('addTimer(&ShengExternalDisplay::sinkPowerTimerFired)') < st_fn.index('if (!sinkPowerTimer && !latchTimer && !vsyncFallbackTimer)') < st_fn.index('PMinit()'), 'timers must be registered and verified before exposing PM callbacks'
    sp_fn = section(EXTERNAL, '    void setPowerOnGate(bool on)', '    void checkLatchComplete()')
    assert sp_fn.index('if (!connected)') < sp_fn.index('sinkPowerTimer'), 'disconnected guard must precede sinkPowerTimer access'
    assert 'sheng_display_standby_request_ext_clock' not in EXTERNAL and 'sheng_dp_request_ext_clock(' in EXTERNAL, 'external display must route clock requests through generation-checked DP helper'
    assert 'if (fallbackTimerArmed && fallbackTimerDeadlineAbs <= wantDeadline)' in EXTERNAL, 'fallback timer must preserve earlier deadlines across repeated kicks'
    assert 'if (vsyncFallbackTimer->wakeAtTime(static_cast<AbsoluteTime>(wantDeadline)) == kIOReturnSuccess)' in EXTERNAL, 'fallback timer must program absolute deadline via wakeAtTime'
    assert 'if (!sinkPowerTimer) return;' in section(EXTERNAL, '    void kickOnce()', '    void announcePowered('), 'borrowed latchTimer must defer submission while D0 retry is pending'
    assert 'if (sinkPowerOnNeeded && !pmOff && !sinkPowerTimer && !vsyncFallbackTimer)' in section(EXTERNAL, '    void checkLatchComplete()', '    bool dispClockReady('), 'sole stalled latchTimer must still service D0 retry at 20ms cadence'
    print('PASS: CTL_1 cancellation, PM blank, failed reports, UBWC retries and cache pressure, deferred stop, hotplug, mode restart and plane-zero stride (ASan/UBSan)')


def check_display_objects(out, mac, gop):
    sdk = Path(subprocess.check_output(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], text=True).strip())
    (out / 'OriginalLegacyFramebufferABI.h').write_text(mac['header'])
    for source in (gop / 'NativeLegacyDisplay.cpp', ROOT / 'package/ShengExternalDisplay.cpp'):
        subprocess.run(['xcrun', '--sdk', 'macosx', 'clang++', '-target', 'arm64e-apple-macos27.0',
                        '-isysroot', sdk, '-mkernel', '-DKERNEL', '-DKERNEL_PRIVATE', '-std=gnu++2b', '-Oz',
                        '-I', sdk / 'System/Library/Frameworks/Kernel.framework/Headers',
                        '-I', out, '-I', gop, '-I', ROOT / 'package',
                        '-c', source, '-o', out / (source.stem + '.o')], check=True)
    # Exercise the builder's actual internal discovery and external import checks in order.
    mac.update(OUT=out, ext_obj=out / 'ShengExternalDisplay.o')
    exec(section(BUILDER, 'def macho(', "sdk = run(['xcrun'"), mac)
    exec(section(BUILDER, 'def object_symbols(', '# The keyboard cover'), mac)
    exec(dedent(section(BUILDER, '    ext_raw = ext_obj.read_bytes()', '    ext_late = OUT')), mac)
    entries = mac['ext_entries']
    assert entries[100][0] == PROPERTIES
    assert entries[333][0].startswith('__ZNK20ShengExternalDisplay15opaque333_35712')
    assert entries[470][0] == '__ZNK20ShengExternalDisplay19are_timings_enabledEv'
    assert entries[471][0] == '__ZN20ShengExternalDisplay25clear_up_swap_queue_gatedEv'
    print(f"PASS: arm64e display objects, {len(mac['slots'])} slots each, "
          f"{len(mac['bindings'])} original bindings, {len(mac['ext_undef'])} external imports")


with tempfile.TemporaryDirectory() as tmp:
    out = Path(tmp)
    mac, _ = generate('26C5035r', out)
    ipad, stubs = generate('24A446', out)
    for symbol in (PROPERTIES, CLEANUP, '_native_legacy_surface_plane_stride'):
        try:
            generate('26C5035r', out, {symbol: '0x0'})
        except SystemExit as error:
            assert symbol in str(error) or 'Incomplete planar IOSurface bindings' in str(error)
        else:
            raise AssertionError(f'Builder accepted a null binding for {symbol}')
    check_hooks(out, mac, stubs)
    gop = next((p for p in (ROOT / 'drivers/GopFramebuffer', ROOT.parent / 'GopFramebuffer',
                            ROOT.parent / 'UniXNU/drivers/GopFramebuffer') if (p / 'NativeLegacyDisplay.cpp').is_file()), None)
    if gop:
        check_external_flips(out, mac, gop)
    else:
        print('SKIP: GopFramebuffer headers unavailable for external flip check')
    if shutil.which('xcrun'):
        regenerate(mac, ipad)
        if gop:
            check_display_objects(out, mac, gop)
        else:
            print('SKIP: GopFramebuffer headers unavailable for arm64e compile')
    else:
        print('SKIP: Xcode unavailable for ABI regeneration and arm64e compile')
