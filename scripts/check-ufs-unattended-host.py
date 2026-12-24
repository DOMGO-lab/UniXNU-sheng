#!/usr/bin/env python3
"""Host verification for UFS-01: dual-boot flash safety, full sparse/SHNGROOT checks, slot-a retry precheck, and log reader target unity."""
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


def make_boot_img(path: Path, version: int = 4, ramdisk_size: int = 4096, kernel_size: int = 4096, truncated: bool = False) -> None:
    hdr = bytearray(4096)
    hdr[0:8] = b'ANDROID!'
    struct.pack_into('<I', hdr, 8, kernel_size)
    struct.pack_into('<I', hdr, 40, version)
    if version == 4:
        struct.pack_into('<I', hdr, 12, ramdisk_size)
        struct.pack_into('<I', hdr, 44, 1584)  # v4 header_size
    else:
        struct.pack_into('<I', hdr, 16, ramdisk_size)
        struct.pack_into('<I', hdr, 36, 4096)  # page size
    if truncated:
        path.write_bytes(bytes(hdr[:48]))
        return
    align = lambda sz: (sz + 4095) // 4096 * 4096
    body_len = align(kernel_size) + (align(ramdisk_size) if ramdisk_size <= 1048576 else 0)
    path.write_bytes(bytes(hdr) + (b'\x00' * body_len))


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
import json, shutil, sys
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
shutil.copyfile(src, dst)
Path(dst.parent / 'repack-args.json').write_text(json.dumps(sys.argv[3:]))
(Path(sys.argv[0]).parent / 'last-repack-args.json').write_text(json.dumps(sys.argv[3:]))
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
    for k in ('USERDATA', 'USERDATA_PART', 'USERDATA_MANIFEST', 'EXTRA_KERNEL_ARGS', 'CAMERA_FRAME', 'CAMERA_KEEP_SECONDS', 'PORT', 'AUTORESET_SECONDS', 'ADDON', 'CORE'):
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
        assert p.returncode != 0 and ('ramdisk exceeds' in p.stderr or 'truncated' in p.stderr)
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

    print('PASS: run-sheng-unattended.sh fail-closed dual-boot, full sparse/SHNGROOT, retry precheck, and slot-a rules')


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
    print('PASS: init and read-sheng-log.py exact PARTNAME matching, DEVTYPE=partition, and builder --partition check')


if __name__ == '__main__':
    test_unattended()
    test_init_and_log_reader()
