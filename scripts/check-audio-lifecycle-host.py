#!/usr/bin/env python3
"""Exercise the production stream methods with a deterministic DMA and APM peer."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'package'
source = (PACKAGE / 'AudioProbe.cpp').read_text()

def function(signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]

signatures = ('void dspState(', 'void dspReceive(', 'bool audioConnected(', 'bool bindAudioSession(',
              'bool commitMap(', 'bool publishAudioState(uint32_t bits) {', 'void publishAudioReady(',
              'int completeSlot(', 'int64_t driftLimit(', 'uint64_t settlePeriods(', 'void syncCapture(',
              'uint32_t nextToken(', 'uint32_t captureMapHandle(', 'bool mapCaptureBuffer(',
              'void pumpStockPlayback() {', 'bool shutdownStockAmps(', 'bool prepareStockAmps(',
              'bool setupAmps(', 'bool playStockAmps(', 'bool outputStockAmps(', 'bool muteStockAmps(',
              'bool unmuteStockAmps(', 'bool pauseStockAmps(', 'bool checkStockAmps(',
              'bool submit(', 'bool graphs(', 'bool powerUpAmps(', 'void startOutput(', 'void stopOutput() {',
              'void syncOutputMute(', 'void syncAmpSolo(', 'void syncDapTuning(',
              'bool askCapture(', 'void startInput(', 'void stopInput() {', 'void captured(',
              'void handle(const ArAnswer &a, uint32_t gen) {', 'void observeStockDspState(', 'bool openGraphs() {', 'bool stockDapPolicy(',
              'bool stageStockGraph(', 'bool resetStockAmps(', 'bool recoverStockOutput() {',
              'bool closeMicGraphs(', 'bool openMicGraphs(', 'bool recoverStockInput() {', 'void serve(',
              'bool waitUp(', 'bool dspReady(', 'void playTone(')
with tempfile.TemporaryDirectory() as tmp:
    out = Path(tmp)
    wire = ('bool send(', 'bool nextAnswer(', 'bool nextServeAnswer(', 'bool exchange(', 'bool command(', 'bool stockCommand(')
    (out / 'audio-wire.inc').write_text('\n\n'.join(function(s) for s in wire))
    thread = function('void audioThread(')
    startup = thread[thread.index('    if (!waitUp('):thread.index('    native_audio_stats[15]')]
    (out / 'audio-lifecycle-production.inc').write_text(
        '\n\n'.join(function(s) for s in signatures) + '\nvoid startup() {\n' + startup + '}\n')
    common = ['-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined', '-I', str(PACKAGE)]
    objects = []
    for name in ('ShengGpr', 'ShengAudioReach', 'ShengCs35l43'):
        obj = out / (name + '.o')
        subprocess.run(['cc', '-std=c11', *common, '-c', str(PACKAGE / (name + '.c')), '-o', str(obj)], check=True)
        objects.append(str(obj))
    exe = out / 'audio-lifecycle-host'
    subprocess.run(['c++', '-std=c++17', *common, '-I', str(out), str(PACKAGE / 'tests/audio_lifecycle_host.cpp'),
                    *objects, '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True,
                            env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0', 'UBSAN_OPTIONS': 'halt_on_error=1'})
    if result.returncode == 0 and result.stdout.startswith('PASS'):
        assert 'defaultAudioTiming(native_stock_audio.available != 0)' in source, 'sheng_audio_probe must use defaultAudioTiming'
        timing_src = out / 'audio_timing_host.cpp'
        timing_src.write_text(
            '#include <cstdint>\n'
            + function('struct AudioTimingDefaults') + ';\n'
            + function('constexpr AudioTimingDefaults defaultAudioTiming(') + '\n'
            '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n'
            'static_assert(defaultAudioTiming(false).periodMs == 1 && defaultAudioTiming(false).inFlight == 2 &&\n'
            '              defaultAudioTiming(false).leadMs == 6 && defaultAudioTiming(false).inLeadMs == 5 &&\n'
            '              defaultAudioTiming(false).micPeriodMs == 2);\n'
            '#else\n'
            'static_assert(defaultAudioTiming(false).periodMs == 10 && defaultAudioTiming(false).inFlight == 4 &&\n'
            '              defaultAudioTiming(false).leadMs == 300 && defaultAudioTiming(false).inLeadMs == 20);\n'
            '#endif\n'
            'static_assert(defaultAudioTiming(true).periodMs == 10 && defaultAudioTiming(true).inFlight == 4 &&\n'
            '              defaultAudioTiming(true).leadMs == 300 && defaultAudioTiming(true).inLeadMs == 20 &&\n'
            '              defaultAudioTiming(true).micPeriodMs == 10);\n'
            'int main() { return 0; }\n'
        )
        for osx in ('0', '1'):
            timing_exe = out / f'audio-timing-osx-{osx}'
            subprocess.run(['c++', '-std=c++17', *common, f'-DXNU_TARGET_OS_OSX={osx}', str(timing_src), '-o', str(timing_exe)], check=True)
            subprocess.run([str(timing_exe)], check=True,
                           env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0', 'UBSAN_OPTIONS': 'halt_on_error=1'})
print(result.stdout.strip())
if result.stderr:
    print(result.stderr, end='')
raise SystemExit(0 if result.returncode == 0 and result.stdout.startswith('PASS') else 1)
