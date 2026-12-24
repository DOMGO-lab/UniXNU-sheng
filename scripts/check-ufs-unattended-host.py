#!/usr/bin/env python3
"""Host checks for UFS-01: dual-boot flash target consistency, slot a/b rules, and log reader target selection."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import stat
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
UNATTENDED = ROOT / 'scripts/run-sheng-unattended.sh'
READ_LOG = ROOT / 'scripts/read-sheng-log.py'
BUILD_IMG = ROOT / 'scripts/build-userdata-root-image.py'
BOARD_TOML = ROOT / 'board.toml'

PART_BYTES = 256 * 1024 * 1024  # 256 MiB synthetic partition


def make_boot_v4(path: Path):
    hdr = bytearray(4096)
    hdr[:8] = b'ANDROID!'
    struct.pack_into('<I', hdr, 16, 4096)  # ramdisk_size
    struct.pack_into('<I', hdr, 40, 4)     # header_version = 4
    path.write_bytes(bytes(hdr))


def make_shngroot_block0(image_bytes: int, corrupt_hash: bool = False) -> bytes:
    blk = bytearray(4096)
    blk[:8] = b'SHNGROOT'
    struct.pack_into('<IIQ', blk, 8, 2, 1, image_bytes)
    digest = bytearray(hashlib.sha256(bytes(blk[:4064])).digest())
    if corrupt_hash:
        digest[0] ^= 0xFF
    blk[4064:4096] = bytes(digest)
    return bytes(blk)


def make_sparse_image(path: Path, part_bytes: int, block0: bytes):
    assert part_bytes % 4096 == 0
    total_blocks = part_bytes // 4096
    hdr = struct.pack('<I4H4I', 0xED26FF3A, 1, 0, 28, 12, 4096, total_blocks, 2, 0)
    chunk0 = struct.pack('<2H2I', 0xCAC1, 0, 1, 12 + 4096)
    chunk1 = struct.pack('<2H2I', 0xCAC3, 0, total_blocks - 1, 12)
    path.write_bytes(hdr + chunk0 + block0 + chunk1)


def make_fake_fastboot(bin_dir: Path):
    fb = bin_dir / 'fastboot'
    fb.write_text(r'''#!/usr/bin/env python3
import json, os, sys
from pathlib import Path

state = json.loads(Path(os.environ['FAKE_FB_STATE']).read_text())
log = Path(os.environ['FAKE_FB_LOG'])
args = sys.argv[1:]
with log.open('a') as f:
    f.write(json.dumps(args) + '\n')

if args == ['devices']:
    print(f"{state['serial']} fastboot")
    sys.exit(0)
if len(args) >= 3 and args[0] == '-s':
    args = args[2:]
if args[0] == 'getvar' and len(args) == 2:
    key = args[1]
    vars_map = state.get('vars', {})
    if key in vars_map and vars_map[key] is not None:
        sys.stderr.write(f'{key}: {vars_map[key]}\nFinished.\n')
        sys.exit(0)
    sys.stderr.write(f'getvar:{key} FAILED (remote: Variable not found)\n')
    sys.exit(1)
if args[0] in ('set_active', 'flash', 'boot'):
    sys.exit(0)
sys.stderr.write(f'unexpected fastboot args: {args}\n')
sys.exit(2)
''')
    fb.chmod(fb.stat().st_mode | stat.S_IXUSR)


def make_sandbox(tmp: Path):
    sandbox = tmp / 'repo'
    (sandbox / 'scripts').mkdir(parents=True)
    shutil.copy2(BOARD_TOML, sandbox / 'board.toml')
    shutil.copy2(UNATTENDED, sandbox / 'scripts/run-sheng-unattended.sh')
    (sandbox / 'scripts/run-sheng-unattended.sh').chmod(0o755)

    # Stub repack-sheng-boot.py: records args and copies input image to output.
    repack = sandbox / 'scripts/repack-sheng-boot.py'
    repack.write_text(r'''#!/usr/bin/env python3
import json, os, shutil, sys
from pathlib import Path
Path(os.environ['FAKE_REPACK_LOG']).write_text(json.dumps(sys.argv[1:]) + '\n')
shutil.copy2(sys.argv[1], sys.argv[2])
''')
    repack.chmod(0o755)

    # Stub read-sheng-log.py: records args and writes a fresh header.txt carrying expected tag.
    reader_stub = sandbox / 'scripts/read-sheng-log.py'
    reader_stub.write_text(r'''#!/usr/bin/env python3
import argparse, json, os, sys
from pathlib import Path
Path(os.environ['FAKE_READER_LOG']).write_text(json.dumps(sys.argv[1:]) + '\n')
ap = argparse.ArgumentParser()
ap.add_argument('--wait', type=int)
ap.add_argument('--out', type=Path)
ap.add_argument('--expected-tag')
ap.add_argument('--partition')
ap.add_argument('--port')
a = ap.parse_args()
run_dir = a.out / 'run-001'
run_dir.mkdir(parents=True, exist_ok=True)
(run_dir / 'header.txt').write_text(f'tag={a.expected_tag}\n')
''')
    reader_stub.chmod(0o755)

    bin_dir = tmp / 'bin'
    bin_dir.mkdir()
    make_fake_fastboot(bin_dir)

    boot_img = tmp / 'boot.img'
    reader_img = tmp / 'reader.img'
    make_boot_v4(boot_img)
    make_boot_v4(reader_img)
    return sandbox, bin_dir, boot_img, reader_img


def run_case(sandbox, bin_dir, boot_img, reader_img, tmp, name, fb_vars, extra_env):
    case_dir = tmp / ('case-' + name)
    case_dir.mkdir(parents=True, exist_ok=True)
    state_file = case_dir / 'fb-state.json'
    fb_log = case_dir / 'fb.log'
    repack_log = case_dir / 'repack.log'
    reader_log = case_dir / 'reader.log'
    out_dir = case_dir / 'out'
    state_file.write_text(json.dumps({'serial': 'TESTSERIAL', 'vars': fb_vars}))
    fb_log.write_text('')

    env = os.environ.copy()
    env['PATH'] = str(bin_dir) + os.pathsep + env.get('PATH', '')
    env['SERIAL'] = 'TESTSERIAL'
    env['READER'] = str(reader_img)
    env['OUT'] = str(out_dir)
    env['FAKE_FB_STATE'] = str(state_file)
    env['FAKE_FB_LOG'] = str(fb_log)
    env['FAKE_REPACK_LOG'] = str(repack_log)
    env['FAKE_READER_LOG'] = str(reader_log)
    for k in ('USERDATA', 'USERDATA_PART', 'USERDATA_MANIFEST', 'EXTRA_KERNEL_ARGS', 'AUTORESET_SECONDS', 'ADDON', 'CORE'):
        env.pop(k, None)
    env.update(extra_env)

    proc = subprocess.run(
        ['bash', str(sandbox / 'scripts/run-sheng-unattended.sh'), str(boot_img), '30'],
        env=env, capture_output=True, text=True, timeout=30
    )
    calls = [json.loads(line) for line in fb_log.read_text().splitlines() if line.strip()]
    repack_args = json.loads(repack_log.read_text()) if repack_log.exists() else []
    reader_args = json.loads(reader_log.read_text()) if reader_log.exists() else []
    return proc, calls, repack_args, reader_args


def has_flash(calls):
    return any('flash' in c for c in calls)


def has_set_active(calls, slot=None):
    for c in calls:
        if 'set_active' in c:
            idx = c.index('set_active')
            if slot is None or (idx + 1 < len(c) and c[idx + 1] == slot):
                return True
    return False


def has_boot(calls):
    return any('boot' in c for c in calls)


def test_unattended():
    with tempfile.TemporaryDirectory(prefix='ufs01-host-') as td:
        tmp = Path(td)
        sandbox, bin_dir, boot_img, reader_img = make_sandbox(tmp)

        image_bytes = 64 * 1024 * 1024
        block0 = make_shngroot_block0(image_bytes)
        block0_sha = hashlib.sha256(block0).hexdigest()

        macos_sparse = tmp / 'macos-root.sparse'
        make_sparse_image(macos_sparse, PART_BYTES, block0)
        macos_sparse.with_suffix('.json').write_text(json.dumps({
            'partition': 'macos',
            'partition_bytes': PART_BYTES,
            'image_bytes': image_bytes,
            'manifest_sha256': block0_sha,
        }))

        userdata_sparse = tmp / 'userdata-root.sparse'
        make_sparse_image(userdata_sparse, PART_BYTES, block0)
        userdata_sparse.with_suffix('.json').write_text(json.dumps({
            'partition': 'userdata',
            'partition_bytes': PART_BYTES,
            'image_bytes': image_bytes,
            'manifest_sha256': block0_sha,
        }))

        # Equal-sized dual-boot GPT variables!
        dual_equal_vars = {
            'product': 'sheng',
            'current-slot': 'a',
            'slot-retry-count:a': '5',
            'partition-size:userdata': hex(PART_BYTES),
            'partition-size:macos': hex(PART_BYTES),
        }

        # 1. Missing USERDATA_PART when USERDATA is set -> refused, ZERO flash.
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'missing-part',
                                     dual_equal_vars, {'USERDATA': str(macos_sparse)})
        assert proc.returncode != 0 and not has_flash(calls), f'missing-part: {proc.returncode} {calls}'

        # 2. Equal-sized partitions, manifest says userdata but USERDATA_PART=macos -> refused, ZERO flash.
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'equal-size-conflict-1',
                                     dual_equal_vars, {'USERDATA': str(userdata_sparse), 'USERDATA_PART': 'macos'})
        assert proc.returncode != 0 and not has_flash(calls), f'equal-size-conflict-1: {proc.returncode} {calls}'

        # 3. Equal-sized partitions, manifest says macos but USERDATA_PART=userdata -> refused, ZERO flash.
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'equal-size-conflict-2',
                                     dual_equal_vars, {'USERDATA': str(macos_sparse), 'USERDATA_PART': 'userdata',
                                                       'EXTRA_KERNEL_ARGS': 'ufs-part=userdata'})
        assert proc.returncode != 0 and not has_flash(calls), f'equal-size-conflict-2: {proc.returncode} {calls}'

        # 4. Target partition missing on device (single-OS disk has no macos) -> refused, ZERO flash.
        single_vars = dict(dual_equal_vars)
        single_vars['partition-size:macos'] = None
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'missing-gpt-target',
                                     single_vars, {'USERDATA': str(macos_sparse), 'USERDATA_PART': 'macos'})
        assert proc.returncode != 0 and not has_flash(calls), f'missing-gpt-target: {proc.returncode} {calls}'

        # 5. GPT capacity mismatch -> refused, ZERO flash.
        bad_size_vars = dict(dual_equal_vars)
        bad_size_vars['partition-size:macos'] = hex(PART_BYTES + 4096)
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'size-mismatch',
                                     bad_size_vars, {'USERDATA': str(macos_sparse), 'USERDATA_PART': 'macos'})
        assert proc.returncode != 0 and not has_flash(calls), f'size-mismatch: {proc.returncode} {calls}'

        # 6. Missing manifest JSON -> refused, ZERO flash.
        no_manifest_sparse = tmp / 'orphan.sparse'
        make_sparse_image(no_manifest_sparse, PART_BYTES, block0)
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'missing-manifest',
                                     dual_equal_vars, {'USERDATA': str(no_manifest_sparse), 'USERDATA_PART': 'macos'})
        assert proc.returncode != 0 and not has_flash(calls), f'missing-manifest: {proc.returncode} {calls}'

        # 7. Corrupt SHNGROOT SHA-256 -> refused, ZERO flash.
        bad_sparse = tmp / 'corrupt.sparse'
        bad_b0 = make_shngroot_block0(image_bytes, corrupt_hash=True)
        make_sparse_image(bad_sparse, PART_BYTES, bad_b0)
        bad_sparse.with_suffix('.json').write_text(json.dumps({
            'partition': 'macos', 'partition_bytes': PART_BYTES, 'image_bytes': image_bytes,
        }))
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'corrupt-shngroot',
                                     dual_equal_vars, {'USERDATA': str(bad_sparse), 'USERDATA_PART': 'macos'})
        assert proc.returncode != 0 and not has_flash(calls), f'corrupt-shngroot: {proc.returncode} {calls}'

        # 8. ufs-part conflict with USERDATA_PART -> refused, ZERO flash.
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'ufs-part-conflict',
                                     dual_equal_vars, {'USERDATA': str(macos_sparse), 'USERDATA_PART': 'macos',
                                                       'EXTRA_KERNEL_ARGS': 'ufs-part=userdata'})
        assert proc.returncode != 0 and not has_flash(calls), f'ufs-part-conflict: {proc.returncode} {calls}'

        # 9. Flashing userdata on dual-boot device (macos exists) without explicit ufs-part=userdata -> refused, ZERO flash.
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'dualboot-userdata-no-ufspart',
                                     dual_equal_vars, {'USERDATA': str(userdata_sparse), 'USERDATA_PART': 'userdata'})
        assert proc.returncode != 0 and not has_flash(calls), f'dualboot-userdata-no-ufspart: {proc.returncode} {calls}'

        # 10. Slot B active -> refused, ZERO flash, ZERO set_active b, ZERO boot.
        slot_b_vars = dict(dual_equal_vars)
        slot_b_vars['current-slot'] = 'b'
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'slot-b-flash',
                                     slot_b_vars, {'USERDATA': str(macos_sparse), 'USERDATA_PART': 'macos'})
        assert proc.returncode != 0 and not has_flash(calls) and not has_set_active(calls) and not has_boot(calls)

        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'slot-b-boot', slot_b_vars, {})
        assert proc.returncode != 0 and not has_set_active(calls) and not has_boot(calls)

        # 11. Slot A with retry count == 4 -> MUST replenish with set_active a (and never b).
        retry4_vars = dict(dual_equal_vars)
        retry4_vars['slot-retry-count:a'] = '4'
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'slot-a-retry-4', retry4_vars, {})
        assert proc.returncode == 0, f'slot-a-retry-4 failed: {proc.stderr}'
        assert has_set_active(calls, 'a') and not has_set_active(calls, 'b') and has_boot(calls)

        # 12. Slot A with retry count == 5 -> MUST NOT call set_active, still boots.
        proc, calls, _, _ = run_case(sandbox, bin_dir, boot_img, reader_img, tmp, 'slot-a-retry-5', dual_equal_vars, {})
        assert proc.returncode == 0, f'slot-a-retry-5 failed: {proc.stderr}'
        assert not has_set_active(calls) and has_boot(calls)

        # 13. Valid dual-boot flash to macos: flashes ONLY macos, sets ufs-part=macos, passes --partition macos to reader.
        proc, calls, repack_args, reader_args = run_case(
            sandbox, bin_dir, boot_img, reader_img, tmp, 'valid-macos-flash',
            dual_equal_vars, {'USERDATA': str(macos_sparse), 'USERDATA_PART': 'macos'}
        )
        assert proc.returncode == 0, f'valid-macos-flash failed: {proc.stderr}'
        flash_calls = [c for c in calls if 'flash' in c]
        assert len(flash_calls) == 1 and flash_calls[0][-2] == 'macos', f'unexpected flash calls: {flash_calls}'
        assert 'ufs-part=macos' in repack_args, f'missing ufs-part=macos in repack: {repack_args}'
        assert '--partition' in reader_args and reader_args[reader_args.index('--partition') + 1] == 'macos', f'bad reader args: {reader_args}'


def test_log_partition_resolution():
    spec = importlib.util.spec_from_file_location('read_sheng_log', READ_LOG)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    with tempfile.TemporaryDirectory(prefix='ufs01-sysfs-') as td:
        sysfs = Path(td)
        def eval_shell(parts, requested):
            for child in sysfs.iterdir():
                shutil.rmtree(child)
            for dev, pname in parts:
                d = sysfs / dev
                d.mkdir()
                (d / 'uevent').write_text(f'DEVNAME={dev}\nPARTNAME={pname}\n')
            snippet = mod.resolve_part_shell(requested).replace('/sys/class/block', str(sysfs))
            out = subprocess.run(['sh', '-c', snippet + 'echo "RES=$P"'], capture_output=True, text=True, check=True).stdout
            return out.strip()

        # Dual-boot default picks macos.
        assert eval_shell([('sda1', 'userdata'), ('sda2', 'macos')], None).endswith('RES=sda2')
        # Single-OS default picks userdata.
        assert eval_shell([('sda1', 'userdata')], None).endswith('RES=sda1')
        # Explicit userdata on dual-boot picks userdata.
        assert eval_shell([('sda1', 'userdata'), ('sda2', 'macos')], 'userdata').endswith('RES=sda1')
        # Explicit macos on single-OS fails with NO fallback.
        out = eval_shell([('sda1', 'userdata')], 'macos')
        assert 'ERR:missing:macos' in out and out.endswith('RES=')
        # Duplicate macos refused, no fallback to userdata.
        out = eval_shell([('sda1', 'userdata'), ('sda2', 'macos'), ('sda3', 'macos')], None)
        assert 'ERR:duplicate:macos' in out and out.endswith('RES=')
        # Duplicate userdata refused.
        out = eval_shell([('sda1', 'userdata'), ('sda2', 'userdata')], 'userdata')
        assert 'ERR:duplicate:userdata' in out and out.endswith('RES=')


def test_build_image_cli():
    # Missing --partition must fail.
    proc = subprocess.run([sys.executable, str(BUILD_IMG), '--dry-run'], capture_output=True, text=True)
    assert proc.returncode != 0, 'build-userdata-root-image.py should require --partition'


if __name__ == '__main__':
    test_unattended()
    test_log_partition_resolution()
    test_build_image_cli()
    print('PASS: UFS-01 unattended flash target/manifest/GPT/ufs-part consistency, equal-size zero-flash, slot a/b rules, and log target resolution')

