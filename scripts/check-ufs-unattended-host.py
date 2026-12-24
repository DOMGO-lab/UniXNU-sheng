#!/usr/bin/env python3
"""Host verification for UFS-01: dual-boot flash safety, full sparse/SHNGROOT checks, slot-a retry precheck, and log reader target unity."""
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import stat
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / 'scripts/run-sheng-unattended.sh'
BUILDER = ROOT / 'scripts/build-userdata-root-image.py'
READ_LOG = ROOT / 'scripts/read-sheng-log.py'
INIT_SCRIPT = ROOT / 'package/linux-log/init'

CHUNK_RAW = 0xCAC1
CHUNK_FILL = 0xCAC2
CHUNK_DONT_CARE = 0xCAC3


def make_boot_img(path: Path, version: int = 4, ramdisk_size: int = 4096, kernel_size: int = 4096,
                  truncated: bool = False, signature_size: int = 0, cmdline: bytes = b'rdinit=/init',
                  omit_sig_body: bool = False, sparse_oversize: bool = False) -> None:
    hdr = bytearray(4096)
    hdr[0:8] = b'ANDROID!'
    struct.pack_into('<I', hdr, 8, kernel_size)
    struct.pack_into('<I', hdr, 40, version)
    if version == 4:
        struct.pack_into('<I', hdr, 12, ramdisk_size)
        struct.pack_into('<I', hdr, 20, 1584)  # real Android boot v4 header_size offset
        hdr[44:44 + len(cmdline)] = cmdline
        struct.pack_into('<I', hdr, 1580, signature_size)
    else:
        struct.pack_into('<I', hdr, 16, ramdisk_size)
        struct.pack_into('<I', hdr, 36, 4096)  # page size
    if truncated:
        path.write_bytes(bytes(hdr[:48]))
        return
    align = lambda sz: (sz + 4095) // 4096 * 4096
    sig_body = 0 if omit_sig_body else align(signature_size)
    total_len = 4096 + align(kernel_size) + align(ramdisk_size) + sig_body
    if sparse_oversize:
        with path.open('wb') as f:
            f.write(hdr)
            f.truncate(total_len)
    else:
        path.write_bytes(bytes(hdr) + (b'\x00' * (total_len - 4096)))


def make_valid_root_image_bytes(os_data: bytes = None, sys_data: bytes = None):
    os_data = os_data if os_data is not None else (b'OSDATA' * 1024)[:4096]
    sys_data = sys_data if sys_data is not None else (b'SYSDAT' * 1024)[:4096]
    os_off = 4096
    os_aligned = (len(os_data) + 4095) & ~4095
    sys_off = os_off + os_aligned
    sys_aligned = (len(sys_data) + 4095) & ~4095
    image_bytes = sys_off + sys_aligned

    block0 = bytearray(4096)
    block0[0:8] = b'SHNGROOT'
    struct.pack_into('<IIQ', block0, 8, 1, 2, image_bytes)
    entries = [
        ('OS', os_off, len(os_data), hashlib.sha256(os_data).digest()),
        ('SystemOS', sys_off, len(sys_data), hashlib.sha256(sys_data).digest()),
    ]
    for idx, (name, off, sz, dig) in enumerate(entries):
        struct.pack_into('<32sQQII32s40s', block0, 24 + 128 * idx, name.encode(), off, sz, 512, 1, dig, bytes(40))
    block0[4064:4096] = hashlib.sha256(bytes(block0[:4064])).digest()

    raw = bytearray(image_bytes)
    raw[0:4096] = block0
    raw[os_off:os_off + len(os_data)] = os_data
    raw[sys_off:sys_off + len(sys_data)] = sys_data
    return bytes(block0), bytes(raw)


def write_sparse_root(path: Path, partition_blocks: int, raw_image: bytes, *,
                      corrupt_block0: bool = False, use_dont_care: bool = False,
                      truncate_tail: bool = False, flip_os_byte: bool = False):
    assert len(raw_image) % 4096 == 0
    raw_blocks = len(raw_image) // 4096
    assert partition_blocks >= raw_blocks
    data = bytearray(raw_image)
    if corrupt_block0:
        data[100] ^= 0xFF
    if flip_os_byte:
        data[4096] ^= 0x01
    tail_blocks = partition_blocks - raw_blocks
    chunks = []
    chunks.append(struct.pack('<2H2I', CHUNK_RAW, 0, raw_blocks, 12 + len(data)) + bytes(data))
    if tail_blocks > 0:
        if use_dont_care:
            chunks.append(struct.pack('<2H2I', CHUNK_DONT_CARE, 0, tail_blocks, 12))
        else:
            chunks.append(struct.pack('<2H2I', CHUNK_FILL, 0, tail_blocks, 16) + struct.pack('<I', 0))
    hdr = struct.pack('<I4H4I', 0xed26ff3a, 1, 0, 28, 12, 4096, partition_blocks, len(chunks), 0)
    blob = hdr + b''.join(chunks)
    if truncate_tail:
        blob = blob[:-16]
    path.write_bytes(blob)
    return hashlib.sha256(bytes(data[:4096])).hexdigest(), hashlib.sha256(bytes(data)).hexdigest()


def make_manifest(path: Path, partition: str, partition_bytes: int, image_bytes: int,
                  manifest_sha256, image_sha256=None, ufs_part_arg=None):
    obj = {
        'partition': partition,
        'partition_bytes': partition_bytes,
        'image_bytes': image_bytes,
        'manifest_sha256': manifest_sha256,
    }
    if image_sha256 is not None:
        obj['image_sha256'] = image_sha256
    if ufs_part_arg is not None:
        obj['ufs_part_arg'] = ufs_part_arg
    path.write_text(json.dumps(obj, indent=2) + '\n')


def make_stub_bin(bin_dir: Path, log_path: Path, vars_file: Path) -> None:
    fb = bin_dir / 'fastboot'
    fb.write_text(f"""#!{sys.executable}
import json, sys
from pathlib import Path
log = Path({str(log_path)!r})
cfg = json.loads(Path({str(vars_file)!r}).read_text())
args = sys.argv[1:]
with log.open('a') as f:
    f.write(json.dumps(args) + '\\n')
if args == ['devices']:
    print(cfg.get('serial', 'MOCK123') + '\\tfastboot')
    sys.exit(0)
if len(args) >= 4 and args[0] == '-s' and args[2] == 'getvar':
    key = args[3]
    getvars = cfg.get('getvars', {{}})
    if key not in getvars:
        sys.stderr.write(f'getvar:{{key}} FAILED (remote: Variable not found)\\n')
        sys.exit(1)
    entry = getvars[key]
    if isinstance(entry, dict):
        sys.stderr.write(entry.get('stderr', ''))
        sys.stdout.write(entry.get('stdout', ''))
        sys.exit(entry.get('rc', 0))
    sys.stderr.write(f'{{key}}: {{entry}}\\n')
    sys.exit(0)
if len(args) >= 4 and args[0] == '-s' and args[2] in ('set_active', 'flash', 'boot', 'erase'):
    sys.exit(0)
sys.exit(0)
""")
    fb.chmod(fb.stat().st_mode | stat.S_IXUSR)


def make_stub_runner_tree(tmp: Path) -> Path:
    tree = tmp / 'repo'
    (tree / 'scripts').mkdir(parents=True)
    (tree / 'board.toml').write_text('[bootimg.image]\nramdisk_max_bytes = 67108864\n')
    shutil_copy(RUNNER, tree / 'scripts/run-sheng-unattended.sh')
    repack = tree / 'scripts/repack-sheng-boot.py'
    repack.write_text(f"""#!{sys.executable}
import json, os, shutil, sys
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
shutil.copyfile(src, dst)
args = sys.argv[3:]
if '--write-effective-part' in args and not os.environ.get('STUB_SKIP_EFFECTIVE_PART'):
    ep_path = Path(args[args.index('--write-effective-part') + 1])
    if 'STUB_EFFECTIVE_PART' in os.environ:
        ep_val = os.environ['STUB_EFFECTIVE_PART']
    else:
        ep_val = ''
        for i, a in enumerate(args):
            if a == '--kernel-arg' and i + 1 < len(args) and args[i + 1].startswith('ufs-part='):
                ep_val = args[i + 1].split('=', 1)[1]
    ep_path.write_text(ep_val + '\\n')
Path(dst.parent / 'repack-args.json').write_text(json.dumps(args))
(Path(sys.argv[0]).parent / 'last-repack-args.json').write_text(json.dumps(args))
""")
    repack.chmod(0o755)
    reader = tree / 'scripts/read-sheng-log.py'
    reader.write_text(f"""#!{sys.executable}
import json, sys
from pathlib import Path
args = sys.argv[1:]
out = Path(args[args.index('--out') + 1])
tag = args[args.index('--expected-tag') + 1]
run_dir = out / ('run-' + tag)
run_dir.mkdir(parents=True, exist_ok=True)
(run_dir / 'header.txt').write_text('tag=' + tag + '\\n')
(out / 'reader-args.json').write_text(json.dumps(args))
""")
    reader.chmod(0o755)
    return tree


def shutil_copy(src: Path, dst: Path) -> None:
    dst.write_bytes(src.read_bytes())
    dst.chmod(0o755)


def run_case(tree: Path, bin_dir: Path, log_path: Path, vars_file: Path, getvars: dict,
             env_extra: dict, out_dir: Path, img_path: Path, reader_path: Path):
    log_path.write_text('')
    vars_file.write_text(json.dumps({'serial': 'MOCK123', 'getvars': getvars}))
    env = os.environ.copy()
    env['PATH'] = str(bin_dir) + ':' + env['PATH']
    env['SERIAL'] = 'MOCK123'
    env['READER'] = str(reader_path)
    env['OUT'] = str(out_dir)
    for k in ('USERDATA', 'USERDATA_PART', 'USERDATA_MANIFEST', 'EXTRA_KERNEL_ARGS', 'CAMERA_FRAME', 'CAMERA_KEEP_SECONDS', 'PORT', 'AUTORESET_SECONDS', 'ADDON', 'CORE', 'STUB_EFFECTIVE_PART', 'STUB_SKIP_EFFECTIVE_PART'):
        env.pop(k, None)
    env.update(env_extra)
    proc = subprocess.run(
        ['bash', str(tree / 'scripts/run-sheng-unattended.sh'), str(img_path), '60'],
        env=env, capture_output=True, text=True, timeout=60,
    )
    calls = [json.loads(line) for line in log_path.read_text().splitlines() if line.strip()]
    return proc, calls


def has_cmd(calls, cmd):
    return any(len(c) >= 3 and c[2] == cmd for c in calls)


def assert_zero_device_writes(calls, label):
    assert not has_cmd(calls, 'flash'), f'{label}: unexpected flash call: {calls}'
    assert not has_cmd(calls, 'erase'), f'{label}: unexpected erase call: {calls}'
    assert not has_cmd(calls, 'set_active'), f'{label}: unexpected set_active call: {calls}'
    assert not has_cmd(calls, 'boot'), f'{label}: unexpected boot call: {calls}'


def test_unattended():
    with tempfile.TemporaryDirectory(prefix='ufs01-host-') as td:
        tmp = Path(td)
        tree = make_stub_runner_tree(tmp)
        bin_dir = tmp / 'bin'
        bin_dir.mkdir()
        log_path = tmp / 'fastboot.log'
        vars_file = tmp / 'vars.json'
        make_stub_bin(bin_dir, log_path, vars_file)

        img_v4 = tmp / 'test-v4.img'
        img_v0 = tmp / 'test-v0.img'
        reader_img = tmp / 'reader.img'
        make_boot_img(img_v4, version=4, ramdisk_size=4096)
        make_boot_img(img_v0, version=0, ramdisk_size=4096)
        make_boot_img(reader_img, version=4, ramdisk_size=4096)

        part_blocks = 16
        part_bytes = part_blocks * 4096
        _, raw_root = make_valid_root_image_bytes()
        img_bytes = len(raw_root)

        sparse_macos = tmp / 'root-macos.sparse'
        b0_sha, img_sha = write_sparse_root(sparse_macos, part_blocks, raw_root)
        make_manifest(tmp / 'root-macos.json', 'macos', part_bytes, img_bytes, b0_sha, img_sha, 'ufs-part=macos')

        sparse_ud = tmp / 'root-userdata.sparse'
        b0_sha_u, img_sha_u = write_sparse_root(sparse_ud, part_blocks, raw_root)
        make_manifest(tmp / 'root-userdata.json', 'userdata', part_bytes, img_bytes, b0_sha_u, img_sha_u, 'ufs-part=userdata')

        dual_eq = {
            'product': 'sheng',
            'current-slot': 'a',
            'slot-retry-count:a': '5',
            'partition-size:macos': hex(part_bytes),
            'partition-size:userdata': hex(part_bytes),
            'all': {
                'rc': 0,
                'stderr': (
                    '(bootloader) usb-speed: high-speed\n'
                    f'(bootloader) partition-size:macos: {hex(part_bytes)}\n'
                    f'(bootloader) partition-size:userdata: {hex(part_bytes)}\n'
                ),
            },
        }

        # 1. Missing USERDATA_PART -> refused, zero writes
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos)}, tmp / 'o1', img_v4, reader_img)
        assert p.returncode != 0 and 'USERDATA_PART' in p.stderr
        assert_zero_device_writes(calls, 'missing USERDATA_PART')

        # 2. Equal-sized partitions, USERDATA_PART=userdata with macos manifest -> refused, zero writes
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'userdata'}, tmp / 'o2', img_v4, reader_img)
        assert p.returncode != 0 and 'disagrees' in p.stderr
        assert_zero_device_writes(calls, 'manifest partition mismatch')

        # 3. Dual-boot: flashing userdata without explicit EXTRA_KERNEL_ARGS ufs-part=userdata -> refused, zero writes
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata'}, tmp / 'o3', img_v4, reader_img)
        assert p.returncode != 0 and 'dual-boot' in p.stderr
        assert_zero_device_writes(calls, 'dual-boot userdata without ufs-part')

        # 4. P0 FAIL-CLOSED: partition-size:macos communication error MUST NOT be treated as single-OS!
        comm_err_vars = {
            'product': 'sheng',
            'current-slot': 'a',
            'slot-retry-count:a': '5',
            'partition-size:userdata': hex(part_bytes),
            'partition-size:macos': {'rc': 1, 'stderr': 'FAILED (Status read failed (No such device))\n'},
        }
        p, calls = run_case(tree, bin_dir, log_path, vars_file, comm_err_vars,
                            {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata'}, tmp / 'o4', img_v4, reader_img)
        assert p.returncode != 0 and 'fail-closed' in p.stderr
        assert_zero_device_writes(calls, 'macos query comm error fail-closed')

        # 5. Single-OS (partition-size:macos explicitly absent): valid userdata flash SUCCEEDS (also tests v0 boot header!)
        single_os = {
            'product': 'sheng',
            'current-slot': 'a',
            'slot-retry-count:a': '5',
            'partition-size:userdata': hex(part_bytes),
            'partition-size:macos': {'rc': 1, 'stderr': 'getvar:partition-size:macos FAILED (remote: Partition not found)\n'},
            'all': {
                'rc': 0,
                'stderr': (
                    '(bootloader) usb-speed: high-speed\n'
                    f'(bootloader) partition-size:userdata: {hex(part_bytes)}\n'
                ),
            },
        }
        p, calls = run_case(tree, bin_dir, log_path, vars_file, single_os,
                            {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata'}, tmp / 'o5', img_v0, reader_img)
        assert p.returncode == 0, p.stderr
        assert [c[3] for c in calls if len(c) >= 4 and c[2] == 'flash'] == ['userdata']
        assert not has_cmd(calls, 'set_active')

        # 6. Sparse image truncated -> refused, zero writes
        sp_trunc = tmp / 'trunc.sparse'
        b0_t, img_t = write_sparse_root(sp_trunc, part_blocks, raw_root, truncate_tail=True)
        make_manifest(tmp / 'trunc.json', 'macos', part_bytes, img_bytes, b0_t, img_t)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sp_trunc), 'USERDATA_PART': 'macos'}, tmp / 'o6', img_v4, reader_img)
        assert p.returncode != 0 and 'truncated' in p.stderr
        assert_zero_device_writes(calls, 'truncated sparse')

        # 7. Sparse image with DONT_CARE chunk -> refused, zero writes
        sp_dc = tmp / 'dc.sparse'
        b0_d, img_d = write_sparse_root(sp_dc, part_blocks, raw_root, use_dont_care=True)
        make_manifest(tmp / 'dc.json', 'macos', part_bytes, img_bytes, b0_d, img_d)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sp_dc), 'USERDATA_PART': 'macos'}, tmp / 'o7', img_v4, reader_img)
        assert p.returncode != 0 and 'DONT_CARE' in p.stderr
        assert_zero_device_writes(calls, 'DONT_CARE sparse')

        # 8. Modified OS window byte with unchanged block0 & JSON -> refused by per-window SHA-256, zero writes
        sp_flip = tmp / 'flip.sparse'
        write_sparse_root(sp_flip, part_blocks, raw_root, flip_os_byte=True)
        make_manifest(tmp / 'flip.json', 'macos', part_bytes, img_bytes, b0_sha, img_sha)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sp_flip), 'USERDATA_PART': 'macos'}, tmp / 'o8', img_v4, reader_img)
        assert p.returncode != 0 and 'SHA-256 mismatch' in p.stderr
        assert_zero_device_writes(calls, 'flipped OS byte')

        # 9. Missing/null manifest_sha256 -> refused, zero writes
        make_manifest(tmp / 'nullsha.json', 'macos', part_bytes, img_bytes, None, img_sha)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos',
                             'USERDATA_MANIFEST': str(tmp / 'nullsha.json')}, tmp / 'o9', img_v4, reader_img)
        assert p.returncode != 0 and 'manifest_sha256' in p.stderr
        assert_zero_device_writes(calls, 'null manifest_sha256')

        # 10. Manifest ufs_part_arg mismatch -> refused, zero writes
        make_manifest(tmp / 'badarg.json', 'macos', part_bytes, img_bytes, b0_sha, img_sha, 'ufs-part=userdata')
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos',
                             'USERDATA_MANIFEST': str(tmp / 'badarg.json')}, tmp / 'o10', img_v4, reader_img)
        assert p.returncode != 0 and 'ufs_part_arg' in p.stderr
        assert_zero_device_writes(calls, 'ufs_part_arg mismatch')

        # 11. Quote-smuggling EXTRA_KERNEL_ARGS -> refused, zero writes
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos',
                             'EXTRA_KERNEL_ARGS': "'test=1 ufs-part=userdata' ufs-part=macos"},
                            tmp / 'o11', img_v4, reader_img)
        assert p.returncode != 0 and 'whitespace' in p.stderr
        assert_zero_device_writes(calls, 'quote-smuggling EXTRA_KERNEL_ARGS')

        # 12. Invalid slot-retry-count:a values MUST fail BEFORE flash (zero flash!)
        for bad_idx, bad_val in enumerate([
            '04', '-1', '0o4', '4 wrong',
            {'rc': 0, 'stderr': 'slot-retry-count:a: 4\nslot-retry-count:a: 7\n'},
            {'rc': 1, 'stderr': 'FAILED (remote: Variable not found)\n'},
        ]):
            bad_vars = dict(dual_eq)
            bad_vars['slot-retry-count:a'] = bad_val
            p, calls = run_case(tree, bin_dir, log_path, vars_file, bad_vars,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                                tmp / f'o12_{bad_idx}', img_v4, reader_img)
            assert p.returncode != 0, f'expected failure for slot-retry-count:a={bad_val!r}'
            assert_zero_device_writes(calls, f'bad slot-retry-count:a={bad_val!r}')

        # 13. Invalid CAMERA_KEEP_SECONDS fails BEFORE flash (zero flash!)
        cam = tmp / 'cam.jpg'
        cam.write_bytes(b'jpg')
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos',
                             'CAMERA_FRAME': str(cam), 'CAMERA_KEEP_SECONDS': '999'},
                            tmp / 'o13', img_v4, reader_img)
        assert p.returncode != 0 and 'CAMERA_KEEP_SECONDS' in p.stderr
        assert_zero_device_writes(calls, 'bad CAMERA_KEEP_SECONDS')

        # 14. Slot b active -> refused, zero writes
        slot_b = dict(dual_eq, **{'current-slot': 'b'})
        p, calls = run_case(tree, bin_dir, log_path, vars_file, slot_b,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'}, tmp / 'o14', img_v4, reader_img)
        assert p.returncode != 0 and 'only slot a' in p.stderr
        assert_zero_device_writes(calls, 'slot b active')

        # 15. Slot a with retries == 4 -> tops up slot a ONLY (never slot b) and flashes macos cleanly
        retry4 = dict(dual_eq, **{'slot-retry-count:a': '4'})
        p, calls = run_case(tree, bin_dir, log_path, vars_file, retry4,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'}, tmp / 'o15', img_v4, reader_img)
        assert p.returncode == 0, p.stderr
        set_actives = [c[3] for c in calls if len(c) >= 4 and c[2] == 'set_active']
        assert set_actives and all(s == 'a' for s in set_actives), f'unexpected set_active: {set_actives}'
        assert [c[3] for c in calls if len(c) >= 4 and c[2] == 'flash'] == ['macos']

        # 16. Boot header v4 ramdisk_size checked at offset 12 (not 16) & truncated reader rejected (I7)
        big_v4 = tmp / 'big-v4.img'
        make_boot_img(big_v4, version=4, ramdisk_size=67108864 + 1)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq, {}, tmp / 'o16', big_v4, reader_img)
        assert p.returncode != 0 and 'encoded ramdisk exceeds' in p.stderr, p.stderr
        assert_zero_device_writes(calls, 'oversized v4 ramdisk')

        trunc_reader = tmp / 'trunc-reader.img'
        make_boot_img(trunc_reader, version=4, ramdisk_size=4096, kernel_size=4096, truncated=True)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                            tmp / 'o16b', img_v4, trunc_reader)
        assert p.returncode != 0 and 'truncated' in p.stderr
        assert_zero_device_writes(calls, 'truncated v4 reader')

        # 17. B1: device not found, generic not found, and 0x0 on partition-size:macos MUST fail-closed (zero flash!)
        for idx_b1, bad_macos in enumerate([
            {'rc': 1, 'stderr': 'fastboot: error: device not found\n'},
            {'rc': 0, 'stderr': 'not found\n'},
            '0x0',
        ]):
            v_b1 = dict(dual_eq)
            v_b1['partition-size:macos'] = bad_macos
            p, calls = run_case(tree, bin_dir, log_path, vars_file, v_b1,
                                {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata'},
                                tmp / f'o17_{idx_b1}', img_v4, reader_img)
            assert p.returncode != 0, f'B1 failed to reject macos={bad_macos!r}'
            assert_zero_device_writes(calls, f'B1 macos={bad_macos!r}')

        # 18. B2: getvar all reporting duplicate partition-size:macos or inconsistent size -> refused, zero writes
        v_dup = dict(dual_eq)
        v_dup['all'] = {'rc': 0, 'stderr': '(bootloader) partition-size:macos: 0x10000\n(bootloader) partition-size:macos: 0x10000\n'}
        p, calls = run_case(tree, bin_dir, log_path, vars_file, v_dup,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                            tmp / 'o18_dup', img_v4, reader_img)
        assert p.returncode != 0 and 'duplicate' in p.stderr
        assert_zero_device_writes(calls, 'B2 duplicate getvar all')

        v_inc = dict(dual_eq)
        v_inc['all'] = {'rc': 0, 'stderr': '(bootloader) partition-size:macos: 0x20000\n'}
        p, calls = run_case(tree, bin_dir, log_path, vars_file, v_inc,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                            tmp / 'o18_inc', img_v4, reader_img)
        assert p.returncode != 0 and 'inconsistent' in p.stderr
        assert_zero_device_writes(calls, 'B2 inconsistent getvar all')

        # 19. B3: conflicting root.json vs root.sparse.json AND duplicate JSON keys -> refused, zero writes
        c_dir = tmp / 'conflict_manifest'
        c_dir.mkdir()
        c_sparse = c_dir / 'root.sparse'
        write_sparse_root(c_sparse, part_blocks, raw_root)
        make_manifest(c_dir / 'root.json', 'macos', part_bytes, img_bytes, b0_sha, img_sha, 'ufs-part=macos')
        make_manifest(c_dir / 'root.sparse.json', 'userdata', part_bytes, img_bytes, b0_sha, img_sha, 'ufs-part=userdata')
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(c_sparse), 'USERDATA_PART': 'macos'},
                            tmp / 'o19_conf', img_v4, reader_img)
        assert p.returncode != 0 and 'conflicting' in p.stderr
        assert_zero_device_writes(calls, 'B3 conflicting manifests')

        dup_man = tmp / 'dup_keys.json'
        dup_man.write_text('{"partition":"userdata","partition":"macos","partition_bytes":65536,"image_bytes":12288,"manifest_sha256":"' + b0_sha + '"}')
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'USERDATA_MANIFEST': str(dup_man)},
                            tmp / 'o19_dupkey', img_v4, reader_img)
        assert p.returncode != 0 and 'duplicate JSON key' in p.stderr
        assert_zero_device_writes(calls, 'B3 duplicate JSON key')

        # 20. B4: USERDATA == $OUT/boot-attempt.json collision -> refused, zero writes
        o20 = tmp / 'o20'
        o20.mkdir()
        coll = o20 / 'boot-attempt.json'
        coll.write_bytes(sparse_macos.read_bytes())
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(coll), 'USERDATA_PART': 'macos', 'USERDATA_MANIFEST': str(tmp / 'root-macos.json')},
                            o20, img_v4, reader_img)
        assert p.returncode != 0 and 'collision' in p.stderr
        assert_zero_device_writes(calls, 'B4 output collision')

        # 21. I3: non-zero trailing FILL after image_bytes -> refused, zero writes
        bad_tail_sp = tmp / 'bad-tail.sparse'
        bad_tail_m = tmp / 'bad-tail.json'
        hdr_bt = struct.pack('<I4H4I', 0xed26ff3a, 1, 0, 28, 12, 4096, 16, 2, 0)
        ch0 = struct.pack('<2H2I', CHUNK_RAW, 0, len(raw_root) // 4096, 12 + len(raw_root)) + raw_root
        ch1 = struct.pack('<2H2I', CHUNK_FILL, 0, 16 - len(raw_root) // 4096, 16) + struct.pack('<I', 0xdeadbeef)
        bad_tail_sp.write_bytes(hdr_bt + ch0 + ch1)
        bad_tail_m.write_text(json.dumps({
            'partition': 'macos', 'ufs_part_arg': 'ufs-part=macos',
            'partition_bytes': 65536, 'image_bytes': len(raw_root),
            'manifest_sha256': b0_sha, 'image_sha256': img_sha,
        }))
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(bad_tail_sp), 'USERDATA_PART': 'macos', 'USERDATA_MANIFEST': str(bad_tail_m)},
                            tmp / 'o21', img_v4, reader_img)
        assert p.returncode != 0 and 'non-zero trailing' in p.stderr
        assert_zero_device_writes(calls, 'I3 non-zero trailing FILL')

        # 22. I5: cross-line getvar and mixed (bootloader) duplicate getvar -> refused, zero writes
        for idx_i5, bad_retry in enumerate([
            {'rc': 0, 'stderr': 'slot-retry-count:a:\n4\n'},
            {'rc': 0, 'stderr': 'slot-retry-count:a: 4\n(bootloader) slot-retry-count:a: 7\n'},
        ]):
            v_i5 = dict(dual_eq)
            v_i5['slot-retry-count:a'] = bad_retry
            p, calls = run_case(tree, bin_dir, log_path, vars_file, v_i5,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                                tmp / f'o22_{idx_i5}', img_v4, reader_img)
            assert p.returncode != 0, f'I5 failed to reject {bad_retry!r}'
            assert_zero_device_writes(calls, f'I5 {bad_retry!r}')

        # 23. I2: repack-sheng-boot.py handles [[entry]] # comment and verifies every XNU entry via TOML
        repack_spec = importlib.util.spec_from_file_location('repack_sheng_boot', ROOT / 'scripts/repack-sheng-boot.py')
        repack_mod = importlib.util.module_from_spec(repack_spec)
        repack_spec.loader.exec_module(repack_mod)
        toml_in = '[[entry]] # default\ntype = "xnu"\nargs = "ufs-part=userdata foo=1"\n\n[[entry]]\ntype = "xnu"\nargs = "ufs-part=userdata bar=2"\n'
        toml_out = repack_mod.change_arguments(toml_in, ['ufs-part=macos'], [])
        assert toml_out.count('ufs-part=macos') == 2 and 'ufs-part=userdata' not in toml_out


        # 24. R3 F1: getvar all rc=1, empty output, or missing target partition -> refused, zero writes
        for label_f1, bad_all in [
            ('rc1', {'rc': 1, 'stderr': 'getvar:all FAILED (remote: Variable not found)\n'}),
            ('empty', {'rc': 0, 'stderr': ''}),
            ('missing_target', {'rc': 0, 'stderr': f'(bootloader) partition-size:userdata: {hex(part_bytes)}\n'}),
            ('partial_rc1', {'rc': 1, 'stderr': f'(bootloader) partition-size:macos: {hex(part_bytes)}\nFAILED (remote: busy)\n'}),
        ]:
            v_f1 = dict(dual_eq)
            v_f1['all'] = bad_all
            p, calls = run_case(tree, bin_dir, log_path, vars_file, v_f1,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                                tmp / f'o24_{label_f1}', img_v4, reader_img)
            assert p.returncode != 0, f'F1 {label_f1} was not rejected'
            assert_zero_device_writes(calls, f'F1 {label_f1}')

        # 25. R3 F2 & F7: mismatched variable absent, unknown variable, absent+busy, and value+absent -> refused, zero writes
        for label_f2, bad_macos in [
            ('other_part', {'rc': 1, 'stderr': 'getvar:partition-size:other FAILED (remote: No such partition)\n'}),
            ('unknown_var', {'rc': 1, 'stderr': 'FAILED (remote: unknown variable)\n'}),
            ('absent_then_busy', {'rc': 1, 'stderr': 'FAILED (remote: Partition not found)\nFAILED (remote: busy)\n'}),
        ]:
            v_f2 = {
                'product': 'sheng', 'current-slot': 'a', 'slot-retry-count:a': '5',
                'partition-size:userdata': hex(part_bytes),
                'partition-size:macos': bad_macos,
                'all': {'rc': 0, 'stderr': f'(bootloader) partition-size:userdata: {hex(part_bytes)}\n'},
            }
            p, calls = run_case(tree, bin_dir, log_path, vars_file, v_f2,
                                {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata'},
                                tmp / f'o25_{label_f2}', img_v4, reader_img)
            assert p.returncode != 0, f'F2 {label_f2} was not rejected'
            assert_zero_device_writes(calls, f'F2 {label_f2}')

        for label_f7, mixed_retry in [
            ('val_and_not_found', {'rc': 0, 'stderr': 'slot-retry-count:a: 4\n(bootloader) slot-retry-count:a: not found\n'}),
            ('val_and_unknown', {'rc': 0, 'stderr': 'slot-retry-count:a: 4\nFAILED (remote: unknown variable)\n'}),
        ]:
            v_f7 = dict(dual_eq)
            v_f7['slot-retry-count:a'] = mixed_retry
            p, calls = run_case(tree, bin_dir, log_path, vars_file, v_f7,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                                tmp / f'o25_{label_f7}', img_v4, reader_img)
            assert p.returncode != 0, f'F7 {label_f7} was not rejected'
            assert_zero_device_writes(calls, f'F7 {label_f7}')

        # 26. R3 F3: fastboot flash receives the private verified snapshot path (not user-mutable USERDATA path)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'},
                            tmp / 'o26_snap', img_v4, reader_img)
        assert p.returncode == 0, p.stderr
        flash_calls = [c for c in calls if len(c) >= 5 and c[2] == 'flash']
        assert len(flash_calls) == 1 and flash_calls[0][3] == 'macos'
        assert flash_calls[0][4] != str(sparse_macos) and 'verified-userdata.sparse' in flash_calls[0][4]

        # 27. R3 F4 & F9: v0 kernel_size=0 and v4 missing signature bytes -> rejected, zero writes
        v0_empty_k = tmp / 'v0-empty-k.img'
        make_boot_img(v0_empty_k, version=0, kernel_size=0, ramdisk_size=4096)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq, {},
                            tmp / 'o27_v0k0', v0_empty_k, reader_img)
        assert p.returncode != 0 and 'empty kernel_size' in p.stderr
        assert_zero_device_writes(calls, 'F9 v0 kernel_size=0')

        v4_trunc_sig = tmp / 'v4-trunc-sig.img'
        make_boot_img(v4_trunc_sig, version=4, kernel_size=4096, ramdisk_size=4096, signature_size=4096, omit_sig_body=True)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq, {},
                            tmp / 'o27_v4sig', v4_trunc_sig, reader_img)
        assert p.returncode != 0 and 'truncated v4 boot image' in p.stderr
        assert_zero_device_writes(calls, 'F9 v4 truncated signature')

        # 28. R3 F6: existing ufs-part in image propagated to reader --partition when no USERDATA/EXTRA_KERNEL_ARGS given
        o28 = tmp / 'o28_prop'
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'STUB_EFFECTIVE_PART': 'userdata'}, o28, img_v4, reader_img)
        assert p.returncode == 0, p.stderr
        rargs = json.loads((o28 / 'reader-args.json').read_text())
        assert '--partition' in rargs and rargs[rargs.index('--partition') + 1] == 'userdata'

        # 29. R3 F8: JSON windows empty / duplicate / bad sha256 -> refused, zero writes
        for label_f8, bad_wins in [
            ('empty_wins', []),
            ('dup_wins', [{'name': 'OS', 'offset': 4096, 'size': 4096, 'sha256': hashlib.sha256(raw_root[4096:8192]).hexdigest()}] * 2),
            ('bad_sha', [
                {'name': 'OS', 'offset': 4096, 'size': 4096, 'sha256': '0' * 64},
                {'name': 'SystemOS', 'offset': 8192, 'size': 4096, 'sha256': '0' * 64},
            ]),
        ]:
            m_f8 = tmp / f'm_f8_{label_f8}.json'
            m_f8.write_text(json.dumps({
                'partition': 'macos', 'ufs_part_arg': 'ufs-part=macos',
                'partition_bytes': part_bytes, 'image_bytes': img_bytes,
                'manifest_sha256': b0_sha, 'image_sha256': img_sha,
                'windows': bad_wins,
            }))
            p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'USERDATA_MANIFEST': str(m_f8)},
                                tmp / f'o29_{label_f8}', img_v4, reader_img)
            if label_f8 == 'dup_wins':
                assert p.returncode != 0 and "windows has duplicate entry name 'OS'" in p.stderr, p.stderr
            elif label_f8 == 'empty_wins':
                assert p.returncode != 0 and 'windows set [] disagrees with SHNGROOT' in p.stderr, p.stderr
            else:
                assert p.returncode != 0 and 'sha256 disagrees with SHNGROOT' in p.stderr, p.stderr
            assert_zero_device_writes(calls, f'F8 {label_f8}')

        # 30. R3 F10: ADDON=$OUT/boot-attempt.json and USERDATA=$OUT/last-raw.gz collision -> refused, input untouched
        o30a = tmp / 'o30_addon'
        o30a.mkdir()
        addon_coll = o30a / 'boot-attempt.json'
        addon_coll.write_bytes(b'NGPUADD2' + b'X' * 32)
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'ADDON': str(addon_coll)}, o30a, img_v4, reader_img)
        assert p.returncode != 0 and 'collision' in p.stderr
        assert addon_coll.read_bytes().startswith(b'NGPUADD2'), 'ADDON input was clobbered!'
        assert_zero_device_writes(calls, 'F10 ADDON collision')

        o30b = tmp / 'o30_lastraw'
        o30b.mkdir()
        lr_coll = o30b / 'last-raw.gz'
        lr_coll.write_bytes(sparse_macos.read_bytes())
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(lr_coll), 'USERDATA_PART': 'macos', 'USERDATA_MANIFEST': str(tmp / 'root-macos.json')},
                            o30b, img_v4, reader_img)
        assert p.returncode != 0 and 'collision' in p.stderr
        assert_zero_device_writes(calls, 'F10 last-raw.gz collision')

        # 31. R4 Blocker 1 + Important 5a: v4 embedded UNXNFAT1 at REAL BootShim(0x150)+FD(0x300000)=0x300150
        # offset (NOT 4 KiB-aligned!), with decoy 'UNXNFAT1' magic inside BootShim, both gzipped and uncompressed + DTB!
        def make_valid_unxnfat1(payload_body: bytes) -> bytes:
            hdr = struct.pack('<8sQII', b'UNXNFAT1', 1024 * 1024, 1024 * 1024, 1)
            ent = struct.pack('<II', 32, len(payload_body))
            return hdr + ent + payload_body

        base_real = bytearray(0x300150)
        base_real[56:60] = b'ARM\x64'
        base_real[0x80:0x88] = b'UNXNFAT1'  # decoy magic inside BootShim must be ignored
        real_packed = make_valid_unxnfat1(b'Z' * 128)
        for gz in (True, False):
            k_blob = repack_mod.pack_v4_embedded(gz, bytes(base_real), real_packed, b'DTB_TRAILER!')
            got_gz, got_base, got_ram, got_dtb = repack_mod.unpack_v4_embedded(k_blob)
            assert got_gz == gz
            assert len(got_base) == 0x300150
            assert got_ram == real_packed
            assert got_dtb == b'DTB_TRAILER!'
        try:
            repack_mod.verify_xnu_toml('[[entry]]\ntype="xnu"\nargs="ufs-part=macos"\n[[entry]]\ntype="xnu"\nargs="ufs-part=userdata"\n')
            raise AssertionError('disagreeing ufs-part should fail')
        except ValueError:
            pass
        # R4 Important 3: confirm_args introducing conflicting ufs-part must fail verify_xnu_toml
        try:
            repack_mod.verify_xnu_toml('[[entry]]\ntype="xnu"\nargs="ufs-part=macos"\nconfirm_args="ufs-part=userdata"\n')
            raise AssertionError('conflicting confirm_args ufs-part should fail')
        except ValueError:
            pass
        # R5 Blocker 2: dual-payload, shifted offset, and mismatched ARM64 image_size must fail unpack_v4_embedded
        dual_buf = bytearray(bytes(base_real) + real_packed + b'\x00' * ((-len(real_packed)) & 0xfff) + real_packed)
        dual_buf += b'\x00' * ((-len(dual_buf)) & 0xfff)
        struct.pack_into('<Q', dual_buf, 0x10, len(dual_buf))
        try:
            repack_mod.unpack_v4_embedded(bytes(dual_buf))
            raise AssertionError('dual-payload v4 kernel must fail')
        except ValueError as exc:
            assert 'found 2' in str(exc), exc
        shift_buf = bytearray(bytes(base_real) + b'\x00' * 0x100 + real_packed)
        shift_buf += b'\x00' * ((-len(shift_buf)) & 0xfff)
        struct.pack_into('<Q', shift_buf, 0x10, len(shift_buf))
        try:
            repack_mod.unpack_v4_embedded(bytes(shift_buf))
            raise AssertionError('shifted-offset v4 payload must fail')
        except ValueError as exc:
            assert 'unexpected offset' in str(exc), exc
        bad_sz_buf = bytearray(bytes(base_real) + real_packed)
        bad_sz_buf += b'\x00' * ((-len(bad_sz_buf)) & 0xfff)
        struct.pack_into('<Q', bad_sz_buf, 0x10, len(bad_sz_buf) + 4096)
        try:
            repack_mod.unpack_v4_embedded(bytes(bad_sz_buf))
            raise AssertionError('mismatched ARM64 image_size must fail')
        except ValueError as exc:
            assert 'ARM64 image_size' in str(exc), exc
        # R5 Important 1: confirm_args as TOML array must be validated for ufs-part conflicts/invalid values
        assert repack_mod.verify_xnu_toml('[[entry]]\ntype="xnu"\nargs="ufs-part=macos"\nconfirm_args=["data-reset=1", "data-reset=2"]\n') == 'macos'
        try:
            repack_mod.verify_xnu_toml('[[entry]]\ntype="xnu"\nargs="ufs-part=macos"\nconfirm_args=["data-reset=1", "ufs-part=userdata"]\n')
            raise AssertionError('conflicting array confirm_args ufs-part should fail')
        except ValueError as exc:
            assert 'conflicting ufs-part' in str(exc), exc
        try:
            repack_mod.verify_xnu_toml('[[entry]]\ntype="xnu"\nargs="ufs-part=macos"\nconfirm_args=["ufs-part=bogus"]\n')
            raise AssertionError('invalid array confirm_args ufs-part should fail')
        except ValueError as exc:
            assert 'invalid ufs-part' in str(exc), exc
        # R6 Important 1: missing ARM64 magic, wrong image_size within page pad (0x301000 vs 0x301150), and bad chunk size rejected
        nomagic_buf = bytearray(bytes(base_real) + real_packed)
        nomagic_buf += b'\x00' * ((-len(nomagic_buf)) & 0xfff)
        nomagic_buf[56:60] = b'NOPE'
        try:
            repack_mod.unpack_v4_embedded(bytes(nomagic_buf))
            raise AssertionError('missing ARM64 magic must fail')
        except ValueError as exc:
            assert 'ARM64 Image header magic' in str(exc), exc
        short_pad_buf = bytearray(bytes(base_real) + real_packed)
        short_pad_buf += b'\x00' * ((-len(short_pad_buf)) & 0xfff)
        struct.pack_into('<Q', short_pad_buf, 0x10, 0x301000)
        try:
            repack_mod.unpack_v4_embedded(bytes(short_pad_buf))
            raise AssertionError('wrong ARM64 image_size 0x301000 must fail')
        except ValueError as exc:
            assert 'expected padded payload end' in str(exc), exc
        bad_chunk_hdr = struct.pack('<8sQII', b'UNXNFAT1', 4096, 4096, 1) + struct.pack('<II', 32, 16) + (b'A' * 16)
        assert repack_mod.parse_unxnfat1_bounds(bad_chunk_hdr, 0) is None
        # R6 Important 2: mixed default (None) and explicit ufs-part across confirm_args options must fail
        try:
            repack_mod.verify_xnu_toml('[[entry]]\ntype="xnu"\nargs="debug=0x144"\nconfirm="Continue?"\nconfirm_titles=["Default","Use userdata"]\nconfirm_args=["data-reset=1","ufs-part=userdata"]\n')
            raise AssertionError('mixed None and explicit ufs-part across confirm_args options must fail')
        except ValueError as exc:
            assert 'disagree on ufs-part' in str(exc), exc

        # 32. R4 Blocker 2: getvar_status absent branch rejects generic Variable not found, unbound FAILED,
        # abnormal rc=2, and contradictory partition-type:macos in getvar all -> ZERO device writes
        for label, bad_macos, extra_all, expect_msg in [
            ('generic_var_not_found', {'rc': 1, 'stderr': 'getvar:partition-size:macos FAILED (remote: Variable not found)\n'}, '', 'transport/device/remote error querying partition-size:macos'),
            ('unbound_part_not_found', {'rc': 1, 'stderr': 'FAILED (remote: Partition not found)\n'}, '', 'transport/device/remote error querying partition-size:macos'),
            ('abnormal_rc_2', {'rc': 2, 'stderr': 'getvar:partition-size:macos FAILED (remote: Partition not found)\n'}, '', 'rc=2'),
            ('contradictory_part_type', {'rc': 1, 'stderr': 'getvar:partition-size:macos FAILED (remote: Partition not found)\n'},
             '(bootloader) partition-type:macos: raw\n', 'partition-type:macos present in getvar all'),
        ]:
            bad_vars = {
                'product': 'sheng', 'current-slot': 'a', 'slot-retry-count:a': '5',
                'partition-size:userdata': hex(part_bytes),
                'partition-size:macos': bad_macos,
                'all': {'rc': 0, 'stderr': f'(bootloader) partition-size:userdata: {hex(part_bytes)}\n' + extra_all},
            }
            p, calls = run_case(tree, bin_dir, log_path, vars_file, bad_vars,
                                {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata'}, tmp / f'o32_{label}', img_v4, reader_img)
            assert p.returncode != 0 and expect_msg in p.stderr, f'{label}: {p.stderr}'
            assert_zero_device_writes(calls, f'R4 Blocker 2 {label}')

        # 33. R4 Blocker 3: input boot image named 'effective-ufs-part.txt' must NOT collide with result file
        coll_img = tmp / 'effective-ufs-part.txt'
        coll_img.write_bytes(img_v4.read_bytes())
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos'}, tmp / 'o33', coll_img, reader_img)
        assert p.returncode == 0, p.stderr
        boot_calls = [c for c in calls if len(c) >= 4 and c[2] == 'boot']
        assert boot_calls and boot_calls[0][3].endswith('boot-tagged.img'), boot_calls

        # 34. R4 Important 1: confirmed macos omitted from getvar all must fail-closed with zero writes
        omit_macos_all = dict(dual_eq)
        omit_macos_all['all'] = {'rc': 0, 'stderr': f'(bootloader) partition-size:userdata: {hex(part_bytes)}\n'}
        p, calls = run_case(tree, bin_dir, log_path, vars_file, omit_macos_all,
                            {'USERDATA': str(sparse_ud), 'USERDATA_PART': 'userdata', 'EXTRA_KERNEL_ARGS': 'ufs-part=userdata'},
                            tmp / 'o34', img_v4, reader_img)
        assert p.returncode != 0 and 'omitted confirmed partition-size:macos' in p.stderr, p.stderr
        assert_zero_device_writes(calls, 'R4 Important 1 omitted confirmed macos')

        # 35. R4 Important 2: JSON windows missing offset/size/sha256 or using bool size:true must fail-closed
        os_sha = hashlib.sha256(raw_root[4096:8192]).hexdigest()
        sys_sha = hashlib.sha256(raw_root[8192:12288]).hexdigest()
        for label, bad_wins, expect_msg in [
            ('missing_fields', [{'name': 'OS'}, {'name': 'SystemOS'}], 'missing required offset/size'),
            ('bool_size', [{'name': 'OS', 'offset': 4096, 'size': True, 'sha256': os_sha},
                           {'name': 'SystemOS', 'offset': 8192, 'size': 4096, 'sha256': sys_sha}], 'offset/size must be integers'),
        ]:
            bm = tmp / f'bad-man-{label}.json'
            man_data = json.loads((tmp / 'root-macos.json').read_text())
            man_data['windows'] = bad_wins
            bm.write_text(json.dumps(man_data))
            p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'USERDATA_MANIFEST': str(bm)},
                                tmp / f'o35_{label}', img_v4, reader_img)
            assert p.returncode != 0 and expect_msg in p.stderr, f'{label}: {p.stderr}'
            assert_zero_device_writes(calls, f'R4 Important 2 {label}')

        # 36. R4 Important 3: missing or empty effective-ufs-part.txt when target is known must fail-closed
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'STUB_SKIP_EFFECTIVE_PART': '1'},
                            tmp / 'o36a', img_v4, reader_img)
        assert p.returncode != 0 and 'effective-ufs-part.txt' in p.stderr, p.stderr
        assert_zero_device_writes(calls, 'R4 Important 3 missing effective-ufs-part.txt')
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'STUB_EFFECTIVE_PART': ''},
                            tmp / 'o36b', img_v4, reader_img)
        assert p.returncode != 0 and 'omitted ufs-part' in p.stderr, p.stderr
        assert_zero_device_writes(calls, 'R4 Important 3 empty effective-ufs-part.txt')

        # 37. R5 Blocker 1: real non-zero v4 signature rejected, while standard uefi-sheng@f8cd578
        # 4096-byte all-zero placeholder signature is accepted and preserved end-to-end by repack-sheng-boot.py main()
        signed_v4 = tmp / 'signed-v4.img'
        make_boot_img(signed_v4, version=4, signature_size=4096)
        sb = bytearray(signed_v4.read_bytes())
        sb[-4096] = 0xAA  # non-zero real signature byte
        signed_v4.write_bytes(bytes(sb))
        p_sig = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                str(signed_v4), str(tmp / 'signed-out.img'), '--kernel-arg', 'build-tag=test'],
                               capture_output=True, text=True)
        assert p_sig.returncode != 0 and 'signed v4' in p_sig.stderr, p_sig.stderr

        # End-to-end repack-sheng-boot.py main() on a real FAT16 ESP payload inside a v4 image with 4096-byte zero placeholder sig
        fat_img = tmp / 'esp-test.fat'
        with fat_img.open('wb') as fh:
            fh.truncate(2 * 1024 * 1024)
        subprocess.run(['mformat', '-i', str(fat_img), '-T', str(2 * 1024 * 1024 // 512), '-h', '64', '-s', '32', '-v', 'SHENGESP', '::'], check=True)
        subprocess.run(['mmd', '-i', str(fat_img), '::/EFI', '::/EFI/UniXNU'], check=True)
        toml_in = tmp / 'unixnu-in.toml'
        toml_in.write_text('[[entry]]\ntype = "xnu"\nargs = "debug=0x144 ufs-part=userdata"\nconfirm_args = ["data-reset=1"]\n')
        subprocess.run(['mcopy', '-i', str(fat_img), str(toml_in), '::/EFI/UniXNU/unixnu.toml'], check=True)
        fat_bytes = fat_img.read_bytes()
        v4_hdr = bytearray(4096)
        v4_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', v4_hdr, 8, 4096, len(fat_bytes), 0, 1584)
        struct.pack_into('<I', v4_hdr, 40, 4)
        struct.pack_into('<I', v4_hdr, 1580, 4096)  # BOOT_IMAGE_V4_SIGNATURE_SIZE = 4096 all-zero placeholder
        zero_sig_v4 = tmp / 'zero-sig-v4.img'
        zero_sig_v4.write_bytes(bytes(v4_hdr) + (b'\x00' * 4096) + fat_bytes + (b'\x00' * 4096))
        zero_sig_out = tmp / 'zero-sig-out.img'
        eff_part_out = tmp / 'zero-sig-eff.txt'
        p_zsig = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                 str(zero_sig_v4), str(zero_sig_out),
                                 '--kernel-arg', 'ufs-part=macos',
                                 '--write-effective-part', str(eff_part_out)],
                                capture_output=True, text=True)
        assert p_zsig.returncode == 0, p_zsig.stderr
        assert eff_part_out.read_text().strip() == 'macos', eff_part_out.read_text()
        out_blob = zero_sig_out.read_bytes()
        assert struct.unpack_from('<I', out_blob, 1580)[0] == 4096
        assert not any(out_blob[-4096:])

        # R6 Blocker: hybrid v4 image with BOTH standalone ramdisk AND embedded BootShim UNXNFAT1 at 0x300150 rejected
        hyb_k = repack_mod.pack_v4_embedded(True, bytes(base_real), real_packed, b'DTB!')
        hyb_k_pad = hyb_k + (b'\x00' * ((-len(hyb_k)) & 0xfff))
        hyb_hdr = bytearray(4096)
        hyb_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', hyb_hdr, 8, len(hyb_k), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', hyb_hdr, 40, 4)
        struct.pack_into('<I', hyb_hdr, 1580, 4096)
        hyb_v4 = tmp / 'hybrid-v4.img'
        hyb_v4.write_bytes(bytes(hyb_hdr) + hyb_k_pad + fat_bytes + (b'\x00' * 4096))
        p_hyb = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                str(hyb_v4), str(tmp / 'hybrid-out.img'), '--kernel-arg', 'ufs-part=macos'],
                               capture_output=True, text=True)
        assert p_hyb.returncode != 0 and 'hybrid v4' in p_hyb.stderr, p_hyb.stderr

        # R7 Blocker 1a: non-canonical out-of-order chunks at 0x300150 (last entry ends before earlier chunk, within 4 KiB page)
        # MUST still be rejected by conservative BootShim hybrid detection!
        ooo_hdr = struct.pack('<8sQII', b'UNXNFAT1', 2 * 1024 * 1024, 1024 * 1024, 2)
        # chunk 0 sits AFTER chunk 1 (offset 64..80), chunk 1 sits at 40..56 (last_end=56 < 80, both within 4096)
        ooo_tbl = struct.pack('<IIII', 64, 16, 40, 16)
        ooo_payload = ooo_hdr + ooo_tbl + (b'A' * 16) + (b'\x00' * 8) + (b'B' * 16)
        ooo_k = gzip.compress(bytes(base_real) + ooo_payload, mtime=0)
        ooo_k_pad = ooo_k + (b'\x00' * ((-len(ooo_k)) & 0xfff))
        ooo_v4_hdr = bytearray(4096)
        ooo_v4_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', ooo_v4_hdr, 8, len(ooo_k), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', ooo_v4_hdr, 40, 4)
        struct.pack_into('<I', ooo_v4_hdr, 1580, 4096)
        ooo_v4 = tmp / 'hybrid-ooo-v4.img'
        ooo_v4.write_bytes(bytes(ooo_v4_hdr) + ooo_k_pad + fat_bytes + (b'\x00' * 4096))
        p_ooo = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                str(ooo_v4), str(tmp / 'hybrid-ooo-out.img'), '--kernel-arg', 'ufs-part=macos'],
                               capture_output=True, text=True)
        assert p_ooo.returncode != 0 and 'hybrid v4' in p_ooo.stderr, p_ooo.stderr

        # R7 Blocker 1b: truncated gzip kernel alongside standalone ramdisk must fail closed (never silently return False)
        trunc_gz = ooo_k[:-12]
        trunc_gz_pad = trunc_gz + (b'\x00' * ((-len(trunc_gz)) & 0xfff))
        tgz_hdr = bytearray(4096)
        tgz_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', tgz_hdr, 8, len(trunc_gz), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', tgz_hdr, 40, 4)
        struct.pack_into('<I', tgz_hdr, 1580, 4096)
        tgz_v4 = tmp / 'hybrid-tgz-v4.img'
        tgz_v4.write_bytes(bytes(tgz_hdr) + trunc_gz_pad + fat_bytes + (b'\x00' * 4096))
        p_tgz = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                str(tgz_v4), str(tmp / 'hybrid-tgz-out.img'), '--kernel-arg', 'ufs-part=macos'],
                               capture_output=True, text=True)
        assert p_tgz.returncode != 0 and 'v4 kernel gzip stream is truncated' in p_tgz.stderr, p_tgz.stderr

        # R7 Blocker 1c: uncompressed kernel with image_size stopping at 0x300150 hiding UNXNFAT1 right at 0x300150 must be rejected
        raw_hide = bytearray(bytes(base_real) + ooo_payload)
        struct.pack_into('<Q', raw_hide, 0x10, 0x300150)  # declared image_size stops before 0x300150
        raw_hide_pad = bytes(raw_hide) + (b'\x00' * ((-len(raw_hide)) & 0xfff))
        rh_hdr = bytearray(4096)
        rh_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', rh_hdr, 8, len(raw_hide), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', rh_hdr, 40, 4)
        struct.pack_into('<I', rh_hdr, 1580, 4096)
        rh_v4 = tmp / 'hybrid-raw-hide-v4.img'
        rh_v4.write_bytes(bytes(rh_hdr) + raw_hide_pad + fat_bytes + (b'\x00' * 4096))
        p_rh = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                               str(rh_v4), str(tmp / 'hybrid-rh-out.img'), '--kernel-arg', 'ufs-part=macos'],
                              capture_output=True, text=True)
        assert p_rh.returncode != 0 and 'hybrid v4' in p_rh.stderr, p_rh.stderr

        # R8 Minor 3a: full-length gzip with corrupted CRC/body must be rejected (covers gzip.BadGzipFile/zlib.error)
        crc_bad_gz = bytearray(gzip.compress(bytes(base_real), mtime=0))
        crc_bad_gz[-8] ^= 0xFF  # flip CRC32 while preserving full length
        crc_pad = bytes(crc_bad_gz) + (b'\x00' * ((-len(crc_bad_gz)) & 0xfff))
        crc_hdr = bytearray(4096)
        crc_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', crc_hdr, 8, len(crc_bad_gz), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', crc_hdr, 40, 4)
        struct.pack_into('<I', crc_hdr, 1580, 4096)
        crc_v4 = tmp / 'hybrid-crc-v4.img'
        crc_v4.write_bytes(bytes(crc_hdr) + crc_pad + fat_bytes + (b'\x00' * 4096))
        p_crc = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                str(crc_v4), str(tmp / 'hybrid-crc-out.img'), '--kernel-arg', 'ufs-part=macos'],
                               capture_output=True, text=True)
        assert p_crc.returncode != 0 and 'v4 kernel gzip decompression failed' in p_crc.stderr, p_crc.stderr

        # R9 Minor 1: real post-write readback failure path through repack_mod.main():
        # valid standalone v4 input passes initial check, write succeeds, controlled Path.read_bytes
        # returns a hybrid v4 image ONLY on final output readback; main() must fail closed without
        # creating --write-effective-part.
        import contextlib, io as _io
        valid_k = bytes(base_real)
        valid_k_pad = valid_k + (b'\x00' * ((-len(valid_k)) & 0xfff))
        valid_hdr = bytearray(4096)
        valid_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', valid_hdr, 8, len(valid_k), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', valid_hdr, 40, 4)
        struct.pack_into('<I', valid_hdr, 1580, 4096)
        post_in = tmp / 'post-readback-in.img'
        post_in.write_bytes(bytes(valid_hdr) + valid_k_pad + fat_bytes + (b'\x00' * 4096))
        post_out = tmp / 'post-readback-out.img'
        post_eff = tmp / 'post-readback-eff.txt'

        hyb_k = bytes(base_real) + b'UNXNFAT1' + b'\x00' * 16
        hyb_k_pad = hyb_k + (b'\x00' * ((-len(hyb_k)) & 0xfff))
        hyb_hdr = bytearray(4096)
        hyb_hdr[0:8] = b'ANDROID!'
        struct.pack_into('<4I', hyb_hdr, 8, len(hyb_k), len(fat_bytes), 0, 1584)
        struct.pack_into('<I', hyb_hdr, 40, 4)
        struct.pack_into('<I', hyb_hdr, 1580, 4096)
        hybrid_readback_blob = bytes(hyb_hdr) + hyb_k_pad + fat_bytes + (b'\x00' * 4096)

        orig_read_bytes = Path.read_bytes
        orig_argv = sys.argv
        readback_injected = False
        def _inject_hybrid_readback(self):
            nonlocal readback_injected
            if self == post_out:
                readback_injected = True
                return hybrid_readback_blob
            return orig_read_bytes(self)
        err_buf = _io.StringIO()
        Path.read_bytes = _inject_hybrid_readback
        try:
            sys.argv = [
                'repack-sheng-boot.py', str(post_in), str(post_out),
                '--kernel-arg', 'ufs-part=macos',
                '--write-effective-part', str(post_eff),
            ]
            with contextlib.redirect_stderr(err_buf):
                try:
                    repack_mod.main()
                    raise AssertionError('expected main() to reject hybrid v4 on final output readback')
                except SystemExit as exc:
                    assert exc.code != 0, f'expected nonzero exit code, got {exc.code}'
        finally:
            Path.read_bytes = orig_read_bytes
            sys.argv = orig_argv
        assert readback_injected, 'controlled post-write readback substitute was never invoked'
        assert 'post-write verification failed: refusing hybrid v4' in err_buf.getvalue(), err_buf.getvalue()
        assert not post_eff.exists(), 'effective-part file must not be created when post-write verification fails'

        # R9 Important 1 & Minor 3: distinguish real TianoCompress integration from MOCKTNO1 structural shim.
        # Unified production core_path discovery; restore process PATH via try/finally; never disguise
        # a mock shim run as a real TianoCompress PASS.
        core_path = (ROOT / '..' / 'UniXNU').resolve()
        assert (core_path / 'scripts' / 'unixnu' / 'ramdisk.py').is_file(), f'missing {core_path}/scripts/unixnu/ramdisk.py'
        sys.path.insert(0, str(core_path / 'scripts'))
        from unixnu import ramdisk as _real_codec
        try:
            _real_codec.compressor(core_path)
            has_real_tiano = True
        except FileNotFoundError:
            has_real_tiano = False

        def _run_embedded_v4_repack(env_override, tag):
            orig_path = os.environ.get('PATH')
            try:
                if env_override is not None:
                    os.environ['PATH'] = env_override['PATH']
                real_packed_fat = tmp / f'esp-packed-{tag}.unxnfat1'
                _real_codec.encode(fat_img, real_packed_fat, core_path)
                expected_dtb = b'DTB_REAL_VERIFY_R8!'
                emb_k = repack_mod.pack_v4_embedded(True, bytes(base_real), real_packed_fat.read_bytes(), expected_dtb)
                emb_k_pad = emb_k + (b'\x00' * ((-len(emb_k)) & 0xfff))
                emb_hdr = bytearray(4096)
                emb_hdr[0:8] = b'ANDROID!'
                struct.pack_into('<4I', emb_hdr, 8, len(emb_k), 0, 0, 1584)
                struct.pack_into('<I', emb_hdr, 40, 4)
                struct.pack_into('<I', emb_hdr, 1580, 4096)
                emb_v4 = tmp / f'emb-v4-{tag}.img'
                emb_v4.write_bytes(bytes(emb_hdr) + emb_k_pad + (b'\x00' * 4096))
                emb_out = tmp / f'emb-out-{tag}.img'
                emb_eff = tmp / f'emb-eff-{tag}.txt'
                p_emb = subprocess.run([sys.executable, str(ROOT / 'scripts/repack-sheng-boot.py'),
                                        str(emb_v4), str(emb_out),
                                        '--kernel-arg', 'ufs-part=macos',
                                        '--write-effective-part', str(emb_eff)],
                                       env=env_override, capture_output=True, text=True)
                assert p_emb.returncode == 0, p_emb.stderr
                assert emb_eff.read_text().strip() == 'macos', emb_eff.read_text()
                out_raw = emb_out.read_bytes()
                out_k_sz, out_r_sz, _, _ = struct.unpack_from('<4I', out_raw, 8)
                out_sig_sz, = struct.unpack_from('<I', out_raw, 1580)
                assert out_r_sz == 0, f'expected empty standalone ramdisk_size==0, got {out_r_sz}'
                assert out_sig_sz == 4096, f'expected 4096B signature_size, got {out_sig_sz}'
                out_k_end = 4096 + ((out_k_sz + 4095) & ~4095)
                assert out_raw[out_k_end:out_k_end + 4096] == b'\x00' * 4096, '4096B signature page must be all zero'
                _, _, _, out_dtb = repack_mod.unpack_v4_embedded(out_raw[4096:4096 + out_k_sz])
                assert out_dtb == expected_dtb, f'DTB mismatch: {out_dtb!r} != {expected_dtb!r}'
            finally:
                if orig_path is None:
                    os.environ.pop('PATH', None)
                else:
                    os.environ['PATH'] = orig_path

        if has_real_tiano:
            _run_embedded_v4_repack(None, 'real')
            embedded_v4_status = 'PASS (real TianoCompress)'
        else:
            # Explicit structural-only mock test; real TianoCompress integration is reported as SKIP.
            tiano_dir = tmp / 'tiano_bin'
            tiano_dir.mkdir(exist_ok=True)
            tiano_shim = tiano_dir / 'TianoCompress'
            tiano_shim.write_text(
                '#!/usr/bin/env python3\n'
                'import sys, zlib\n'
                'from pathlib import Path\n'
                'args = sys.argv[1:]\n'
                'mode = "-e" if "-e" in args else "-d"\n'
                'out_p = Path(args[args.index("-o") + 1])\n'
                'in_p = Path(args[-1])\n'
                'data = in_p.read_bytes()\n'
                'if mode == "-e":\n'
                '    out_p.write_bytes(b"MOCKTNO1" + zlib.compress(data, 1))\n'
                'else:\n'
                '    assert data[:8] == b"MOCKTNO1"\n'
                '    out_p.write_bytes(zlib.decompress(data[8:]))\n'
            )
            tiano_shim.chmod(0o755)
            mock_env = dict(os.environ)
            mock_env['PATH'] = str(tiano_dir) + os.pathsep + mock_env.get('PATH', '')
            _run_embedded_v4_repack(mock_env, 'mock')
            print('SKIP: real embedded v4 repack requires TianoCompress (ran structural MOCKTNO1 shim only)')
            embedded_v4_status = 'SKIP (missing TianoCompress; structural MOCKTNO1 only)'

        # 38. R5 Important 2: existing colliding CAMERA_FRAME rejected, non-existent colliding CAMERA_FRAME rejected,
        # and non-existent non-colliding CAMERA_FRAME succeeds without FileNotFoundError
        o38 = tmp / 'o38'
        o38.mkdir()
        cam_coll = o38 / 'boot-attempt.json'
        cam_coll.write_bytes(b'JPEG')
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'CAMERA_FRAME': str(cam_coll), 'CAMERA_KEEP_SECONDS': '10'},
                            o38, img_v4, reader_img)
        assert p.returncode != 0 and 'collision' in p.stderr, p.stderr
        assert_zero_device_writes(calls, 'R4 Minor CAMERA_FRAME collision')

        o38b = tmp / 'o38b'
        o38b.mkdir()
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'CAMERA_FRAME': str(o38b / 'boot-attempt.json'), 'CAMERA_KEEP_SECONDS': '10'},
                            o38b, img_v4, reader_img)
        assert p.returncode != 0 and 'collision' in p.stderr, p.stderr
        assert_zero_device_writes(calls, 'R5 Important 2 non-existent colliding CAMERA_FRAME')
        if sys.platform == 'darwin':
            o38ci = tmp / 'o38ci'
            o38ci.mkdir()
            p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                                {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'CAMERA_FRAME': str(o38ci / 'Boot-Attempt.json'), 'CAMERA_KEEP_SECONDS': '10'},
                                o38ci, img_v4, reader_img)
            assert p.returncode != 0 and 'collision' in p.stderr, p.stderr
            assert_zero_device_writes(calls, 'R7 Minor Darwin case-insensitive CAMERA_FRAME collision')

        lazy_cam = tmp / 'lazy-camera-frame.jpg'
        assert not lazy_cam.exists()
        p, calls = run_case(tree, bin_dir, log_path, vars_file, dual_eq,
                            {'USERDATA': str(sparse_macos), 'USERDATA_PART': 'macos', 'CAMERA_FRAME': str(lazy_cam), 'CAMERA_KEEP_SECONDS': '10'},
                            tmp / 'o38c', img_v4, reader_img)
        assert p.returncode == 0, p.stderr

    print(f'PASS: run-sheng-unattended.sh fail-closed dual-boot, full sparse/SHNGROOT, retry precheck, and slot-a rules [real embedded v4: {embedded_v4_status}]')


def test_init_and_log_reader():
    spec = importlib.util.spec_from_file_location('read_sheng_log', READ_LOG)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    snippet = mod.resolve_part_shell('macos')
    assert 'grep -Fqx "DEVTYPE=partition"' in snippet and 'grep -Fqx "PARTNAME=${_n}"' in snippet
    init_src = INIT_SCRIPT.read_text()
    assert 'grep -Fqx "DEVTYPE=partition"' in init_src and 'grep -Fqx "PARTNAME=${_name}"' in init_src
    assert 'echo "$PNAME" > /run/macroot.part' in init_src
    with tempfile.TemporaryDirectory(prefix='ufs01-sysfs-') as td:
        sysfs = Path(td)
        for dev, devtype, partname in [
            ('sda', 'disk', 'macos'),
            ('sda1', 'partition', 'userdata'),
            ('sda2', 'partition', 'macos'),
        ]:
            d = sysfs / dev
            d.mkdir()
            (d / 'uevent').write_text(f'DEVTYPE={devtype}\nPARTNAME={partname}\n')
        cmd = snippet.replace('/sys/class/block/*/uevent', f'{sysfs}/*/uevent') + 'echo RES:$P'
        out = subprocess.check_output(['sh', '-c', cmd], text=True)
        assert 'RES:sda2' in out, out
        cmd_lit = (
            'find_u() { _n=$1; _f=; _c=0; '
            f'for u in {sysfs}/*/uevent; do [ -e "$u" ] || continue; '
            'if grep -Fqx "DEVTYPE=partition" "$u" && grep -Fqx "PARTNAME=${_n}" "$u"; then _f=$(basename "$(dirname "$u")"); _c=$((_c + 1)); fi; done; '
            'if [ "$_c" -eq 1 ]; then echo "$_f"; return 0; fi; return 1; }; '
            'if P=$(find_u "mac.s"); then echo MATCH:$P; else echo NOMATCH; fi'
        )
        out_lit = subprocess.check_output(['sh', '-c', cmd_lit], text=True)
        assert 'NOMATCH' in out_lit, out_lit
    p = subprocess.run([sys.executable, str(BUILDER), '--dry-run'], capture_output=True, text=True)
    assert p.returncode != 0

    # R5 Minor 1: actually invoke production mod.fetch() with a shimmed mod.Shell to verify cache invalidation,
    # re-dump, unified export partition, and cleanup-on-failure.
    import gzip as _gzip
    win_buf = bytearray(mod.LOG_BLOCKS * mod.BLOCK)
    # Build a v4 log header with a 2-block export+diag region below the log window (export_below=2)
    exp_raw = b'M2VCACH1' + struct.pack('<I', 1) + b'/' + struct.pack('<I', 1) + struct.pack('<IIIIQ', 5, 0o644, 0, 0, 2) + b'a.txt' + b'ok'
    exp_blob = b'SHEXR001' + struct.pack('<II', len(exp_raw), len(exp_raw)) + exp_raw
    diag_raw = b'M2VCACH1' + struct.pack('<I', 1) + b'/' + struct.pack('<I', 1) + struct.pack('<IIIIQ', 5, 0o644, 0, 0, 2) + b'd.txt' + b'dg'
    diag_blob = b'SHEXR001' + struct.pack('<II', len(diag_raw), len(diag_raw)) + diag_raw
    mod.HEADER.pack_into(win_buf, 0, b'SHLOG001', 4, *([0] * 17), b'\x00' * 32)
    mod.EXPORT.pack_into(win_buf, mod.HEADER.size, 0, 2, len(exp_blob), 1)
    mod.EXPORT3.pack_into(win_buf, mod.HEADER.size + mod.EXPORT.size, 2)
    mod.DIAG4.pack_into(win_buf, mod.HEADER.size + mod.EXPORT.size + mod.EXPORT3.size, 1, len(diag_blob))
    fake_gz = _gzip.compress(bytes(win_buf))
    fake_exp_gz = _gzip.compress(exp_blob + b'\x00' * (4096 - len(exp_blob)))
    fake_diag_gz = _gzip.compress(diag_blob + b'\x00' * (4096 - len(diag_blob)))
    orig_shell = mod.Shell
    for fail_dd, req_part, resolved_part in [(False, None, 'macos'), (True, None, 'macos'), (False, 'userdata', 'userdata')]:
        instances = []
        exact_part_shell = mod.resolve_part_shell(resolved_part)
        class FakePort:
            def __init__(self, events):
                self.events = events
            def send(self, text):
                self.events.append(('send', text))
        class FakeShell:
            def __init__(self, port_path):
                self.port_path = port_path
                self.cmds = []
                self.events = []
                self.port = FakePort(self.events)
                self.closed = False
                instances.append(self)
            def run(self, cmd, timeout=30):
                self.cmds.append(cmd)
                if 'cat /run/macroot.part' in cmd:
                    return b'unknown_stale_marker\n'
                if 'OK:$P:' in cmd:
                    return f'OK:sda2:{resolved_part}\n'.encode()
                if 'dd if=/dev/$P of=/run/log.bin' in cmd:
                    if fail_dd:
                        return b'ERR:dd\n'
                    return f'{mod.LOG_BLOCKS * mod.BLOCK}\n'.encode()
                if 'dd if=/dev/$P of=/run/export.bin' in cmd:
                    assert exact_part_shell in cmd, f'export cmd missing exact resolve_part_shell({resolved_part!r}): {cmd}'
                    assert f'skip=$((B - {mod.LOG_BLOCKS} - 2 + 0))' in cmd and 'count=1' in cmd, f'unexpected export skip/count: {cmd}'
                    return f'{mod.BLOCK}\n'.encode()
                if 'dd if=/dev/$P of=/run/diag.bin' in cmd:
                    assert exact_part_shell in cmd, f'diag cmd missing exact resolve_part_shell({resolved_part!r}): {cmd}'
                    assert f'skip=$((B - {mod.LOG_BLOCKS} - 2 + 1))' in cmd and 'count=1' in cmd, f'unexpected diag skip/count: {cmd}'
                    return f'{mod.BLOCK}\n'.encode()
                return b''
            def pull(self, path, timeout=120, retries=6):
                if path == '/run/log.bin':
                    return fake_gz
                if path == '/run/export.bin':
                    return fake_exp_gz
                if path == '/run/diag.bin':
                    return fake_diag_gz
                raise AssertionError(f'unexpected pull {path}')
            def close(self):
                self.closed = True
                self.events.append(('close', None))
        mod.Shell = FakeShell
        try:
            with tempfile.TemporaryDirectory(prefix='ufs01-fetch-') as ftmp:
                out_dir = Path(ftmp) / 'out'
                if fail_dd:
                    try:
                        mod.fetch('/dev/null', out_dir, reboot=True, partition=req_part)
                        raise AssertionError('expected SystemExit on simulated dd failure')
                    except SystemExit as exc:
                        assert 'failed to read log window' in str(exc), exc
                else:
                    mod.fetch('/dev/null', out_dir, reboot=True, partition=req_part)
                    assert (out_dir / 'last-raw.gz').exists()
                    assert any('dd if=/dev/$P of=/run/export.bin' in c for c in instances[0].cmds), 'export region not read'
                    assert any('dd if=/dev/$P of=/run/diag.bin' in c for c in instances[0].cmds), 'diag region not read'
                    run_dirs = [p for p in out_dir.iterdir() if p.is_dir()]
                    assert len(run_dirs) == 1
                    assert (run_dirs[0] / 'export' / 'files' / 'a.txt').read_bytes() == b'ok'
                    assert (run_dirs[0] / 'diag' / 'files' / 'd.txt').read_bytes() == b'dg'
                assert len(instances) == 1 and instances[0].closed, 'Shell.close() must run in finally'
                assert instances[0].events == [('send', '/bin/rebootbl\n'), ('close', None)], instances[0].events
                assert any('rm -f /run/macroot.part /run/log.bin' in c and 'dd if=/dev/$P of=/run/log.bin' in c and exact_part_shell in c for c in instances[0].cmds)
        finally:
            mod.Shell = orig_shell
    rlog_src = READ_LOG.read_text()
    assert 'try:' in rlog_src and 'finally:' in rlog_src
    assert '/run/macroot.part' in rlog_src
    assert 'resolve_part_shell' in rlog_src

    print('PASS: init and read-sheng-log.py exact PARTNAME matching, DEVTYPE=partition, and builder --partition check')


if __name__ == '__main__':
    test_unattended()
    test_init_and_log_reader()
