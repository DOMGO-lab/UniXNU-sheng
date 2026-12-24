#!/usr/bin/env bash
# Run one timed image, retrieve its Linux log and confirm the final fastboot state.
# Usage: SERIAL=<serial> READER=<reader.img> [AUTORESET_SECONDS=180] [ADDON=<runtime.bin>] [CORE=<checkout>] [EXTRA_KERNEL_ARGS="icon-cb=1:4"] [USERDATA=<full.sparse> USERDATA_PART=macos|userdata [USERDATA_MANIFEST=<image.json>]] [OUT=<directory>] run-sheng-unattended.sh IMAGE [wait_seconds=600]
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
exec python3 - "$ROOT" "$@" <<'PY'
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import tomllib

VALID_PARTITIONS = ('userdata', 'macos')
CHUNK_TYPE_RAW = 0xCAC1
CHUNK_TYPE_FILL = 0xCAC2
CHUNK_TYPE_DONT_CARE = 0xCAC3

root = Path(sys.argv[1])
if len(sys.argv) not in (3, 4):
    sys.exit('usage: run-sheng-unattended.sh IMAGE [wait_seconds=600]')
image = Path(sys.argv[2]).resolve()
limit = int(sys.argv[3]) if len(sys.argv) == 4 else 600
serial = os.environ.get('SERIAL')
reader = Path(os.environ.get('READER', root / 'out/sheng/boot/sheng-linux-log.img')).resolve()
output = Path(os.environ.get('OUT', root / 'build/sheng-logs')).resolve()
userdata = Path(os.environ['USERDATA']).resolve() if os.environ.get('USERDATA') else None
raw_userdata_part = os.environ.get('USERDATA_PART', '').strip()
if userdata is not None:
    if not raw_userdata_part:
        sys.exit('USERDATA requires explicit USERDATA_PART=userdata or USERDATA_PART=macos')
    if raw_userdata_part not in VALID_PARTITIONS:
        sys.exit('USERDATA_PART must be userdata or macos')
    userdata_part = raw_userdata_part
elif raw_userdata_part:
    if raw_userdata_part not in VALID_PARTITIONS:
        sys.exit('USERDATA_PART must be userdata or macos')
    userdata_part = raw_userdata_part
else:
    userdata_part = None

extra_args = shlex.split(os.environ.get('EXTRA_KERNEL_ARGS', ''))
ufs_parts_in_args = []
for value in extra_args:
    key, sep, val = value.partition('=')
    if key in ('autoreset', 'diag-export', 'build-tag'):
        sys.exit('EXTRA_KERNEL_ARGS uses diagnostics; the runner owns deadlines and the boot tag')
    if key == 'ufs-part':
        if not sep or val not in VALID_PARTITIONS:
            sys.exit(f'EXTRA_KERNEL_ARGS has invalid ufs-part={val!r}; expected userdata or macos')
        ufs_parts_in_args.append(val)
if len(set(ufs_parts_in_args)) > 1:
    sys.exit(f'EXTRA_KERNEL_ARGS has conflicting ufs-part values: {ufs_parts_in_args}')
explicit_ufs_part = ufs_parts_in_args[0] if ufs_parts_in_args else None

if userdata_part is not None and explicit_ufs_part is not None and userdata_part != explicit_ufs_part:
    sys.exit(f'target conflict: USERDATA_PART={userdata_part} disagrees with EXTRA_KERNEL_ARGS ufs-part={explicit_ufs_part}')

if not image.is_file() or not reader.is_file() or limit <= 0:
    sys.exit('require existing test and reader images and a positive timeout')
if userdata is not None and not userdata.is_file():
    sys.exit('USERDATA must name the full-partition sparse image')


def load_userdata_manifest(sparse_path):
    explicit = os.environ.get('USERDATA_MANIFEST', '').strip()
    if explicit:
        candidate = Path(explicit).resolve()
        if not candidate.is_file():
            sys.exit(f'USERDATA_MANIFEST not found: {candidate}')
        candidates = [candidate]
    else:
        candidates = [
            sparse_path.with_suffix('.json'),
            sparse_path.parent / (sparse_path.name + '.json'),
        ]
    for candidate in candidates:
        if candidate.is_file():
            try:
                data = json.loads(candidate.read_text())
            except (OSError, ValueError) as exc:
                sys.exit(f'invalid USERDATA manifest {candidate}: {exc}')
            if not isinstance(data, dict):
                sys.exit(f'USERDATA manifest {candidate} must be a JSON object')
            return candidate, data
    sys.exit('USERDATA requires a matching image manifest JSON (set USERDATA_MANIFEST or place <image>.json beside USERDATA)')


def inspect_sparse_root_image(sparse_path):
    with sparse_path.open('rb') as source:
        header = source.read(28)
        if len(header) != 28:
            sys.exit('USERDATA has no Android sparse header')
        magic, major, _, file_hdr_sz, chunk_hdr_sz, block_sz, total_blocks, total_chunks, _ = struct.unpack('<I4H4I', header)
        if magic != 0xed26ff3a or major != 1 or file_hdr_sz < 28 or chunk_hdr_sz < 12 or block_sz != 4096 or total_blocks == 0 or total_chunks == 0:
            sys.exit('USERDATA has an invalid Android sparse header (expected v1, 4096-byte blocks)')
        if file_hdr_sz > 28:
            source.seek(file_hdr_sz)
        chunk_hdr = source.read(chunk_hdr_sz)
        if len(chunk_hdr) != chunk_hdr_sz:
            sys.exit('USERDATA sparse image is truncated before first chunk')
        ctype, _, chunk_blocks, total_sz = struct.unpack_from('<2H2I', chunk_hdr, 0)
        if ctype != CHUNK_TYPE_RAW or chunk_blocks < 1 or total_sz < chunk_hdr_sz + 4096:
            sys.exit('USERDATA sparse image block 0 must be a raw SHNGROOT manifest block')
        block0 = source.read(4096)
        if len(block0) != 4096:
            sys.exit('USERDATA sparse image is truncated inside block 0')
    if block0[:8] != b'SHNGROOT':
        sys.exit('USERDATA block 0 does not carry a SHNGROOT manifest')
    version, count, image_bytes = struct.unpack_from('<IIQ', block0, 8)
    if version not in (1, 2) or count == 0:
        sys.exit(f'USERDATA SHNGROOT manifest has invalid version/count ({version}/{count})')
    if hashlib.sha256(block0[:4064]).digest() != block0[4064:4096]:
        sys.exit('USERDATA SHNGROOT manifest SHA-256 mismatch')
    total_bytes = block_sz * total_blocks
    if image_bytes == 0 or image_bytes > total_bytes:
        sys.exit(f'USERDATA SHNGROOT image_bytes ({image_bytes}) exceeds sparse partition size ({total_bytes})')
    return total_bytes, image_bytes, hashlib.sha256(block0).hexdigest()


userdata_manifest = None
sparse_total_bytes = None
if userdata is not None:
    manifest_path, userdata_manifest = load_userdata_manifest(userdata)
    manifest_part = userdata_manifest.get('partition')
    if manifest_part not in VALID_PARTITIONS:
        sys.exit(f'USERDATA manifest {manifest_path} missing valid partition field (got {manifest_part!r})')
    if manifest_part != userdata_part:
        sys.exit(f'target conflict: USERDATA_PART={userdata_part} disagrees with image manifest partition={manifest_part}')
    manifest_part_bytes = userdata_manifest.get('partition_bytes')
    manifest_image_bytes = userdata_manifest.get('image_bytes')
    if not isinstance(manifest_part_bytes, int) or manifest_part_bytes <= 0 or manifest_part_bytes % 4096 != 0:
        sys.exit(f'USERDATA manifest {manifest_path} has invalid partition_bytes={manifest_part_bytes!r}')
    if not isinstance(manifest_image_bytes, int) or manifest_image_bytes <= 0 or manifest_image_bytes > manifest_part_bytes:
        sys.exit(f'USERDATA manifest {manifest_path} has invalid image_bytes={manifest_image_bytes!r}')
    sparse_total_bytes, shngroot_image_bytes, block0_sha = inspect_sparse_root_image(userdata)
    if sparse_total_bytes != manifest_part_bytes:
        sys.exit(f'size conflict: sparse image covers {sparse_total_bytes} bytes but manifest partition_bytes is {manifest_part_bytes}')
    if shngroot_image_bytes != manifest_image_bytes:
        sys.exit(f'manifest conflict: SHNGROOT image_bytes ({shngroot_image_bytes}) != manifest image_bytes ({manifest_image_bytes})')
    expected_manifest_sha = userdata_manifest.get('manifest_sha256')
    if expected_manifest_sha is not None and expected_manifest_sha != block0_sha:
        sys.exit('manifest conflict: SHNGROOT block 0 SHA-256 disagrees with manifest_sha256')

maximum = tomllib.loads((root / 'board.toml').read_text())['bootimg']['image']['ramdisk_max_bytes']
for candidate in (image, reader):
    with candidate.open('rb') as source:
        header = source.read(48)
    if len(header) < 48 or header[:8] != b'ANDROID!':
        sys.exit(f'{candidate}: require an Android boot image')
    if struct.unpack_from('<I', header, 40)[0] != 4:
        sys.exit(f'{candidate}: sheng unattended tests require boot header v4')
    if struct.unpack_from('<I', header, 16)[0] > maximum:
        sys.exit(f'{candidate}: encoded ramdisk exceeds the {maximum}-byte sheng limit')
if sys.platform == 'darwin':
    subprocess.Popen(['/usr/bin/caffeinate', '-is', '-w', str(os.getpid())], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def devices():
    result = subprocess.run(['fastboot', 'devices'], capture_output=True, text=True, check=True, timeout=10)
    return [line.split()[0] for line in result.stdout.splitlines() if line.split()]


if not serial:
    found = devices()
    if len(found) != 1:
        sys.exit('set SERIAL when exactly one fastboot device is not present')
    serial = found[0]


def getvar(name, required=True):
    result = subprocess.run(['fastboot', '-s', serial, 'getvar', name],
                            capture_output=True, text=True, timeout=15)
    combined = result.stdout + result.stderr
    match = re.search(r'^' + re.escape(name) + r':\s*(\S+)', combined, re.M)
    if result.returncode != 0 or not match:
        if required:
            raise SystemExit(f'{serial}: fastboot did not report {name}')
        return None
    return match[1]


def ensure_slot_a_ready():
    slot = getvar('current-slot', required=True)
    if slot != 'a':
        raise SystemExit(f'{serial}: refusing to set slot {slot!r} active or boot from it; only slot a is permitted')
    retry_raw = getvar('slot-retry-count:a', required=True)
    try:
        retries = int(retry_raw, 0)
    except ValueError:
        raise SystemExit(f'{serial}: invalid slot-retry-count:a value {retry_raw!r}')
    if retries <= 4:
        subprocess.run(['fastboot', '-s', serial, 'set_active', 'a'], check=True, timeout=15)


def wait_fastboot(seconds, observe=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if observe is not None:
            observe()
        if serial in devices():
            try:
                result = subprocess.run(['fastboot', '-s', serial, 'getvar', 'product'],
                                        capture_output=True, text=True, timeout=5)
                if result.returncode == 0 and re.search(r'^product:\s*sheng\s*$', result.stdout + result.stderr, re.M):
                    return
            except subprocess.TimeoutExpired:
                pass
        time.sleep(2)
    raise SystemExit(f'{serial}: fastboot did not appear within {seconds}s; evidence retained in {output}')


def boot(path):
    ensure_slot_a_ready()
    try:
        subprocess.run(['fastboot', '-s', serial, 'boot', str(path)], check=True, timeout=120)
    except subprocess.TimeoutExpired:
        print(f'{serial}: boot acknowledgement timed out; waiting for the image return timer', flush=True)
        return False
    return True


wait_fastboot(30)
if userdata is not None:
    if getvar('product') != 'sheng':
        sys.exit('USERDATA requires the sheng product')
    # Verify slot a before any whole-partition flash.
    slot_before_flash = getvar('current-slot', required=True)
    if slot_before_flash != 'a':
        sys.exit(f'{serial}: refusing to flash {userdata_part} while current-slot is {slot_before_flash!r} (only slot a is permitted)')
    part_size_raw = getvar('partition-size:' + userdata_part, required=False)
    if not part_size_raw:
        sys.exit(f'{serial}: target GPT partition {userdata_part} does not exist on device')
    partition = int(part_size_raw, 0)
    if partition <= 0:
        sys.exit(f'{serial}: target GPT partition {userdata_part} reported invalid size {partition}')
    macos_size_raw = getvar('partition-size:macos', required=False)
    has_macos_part = bool(macos_size_raw and int(macos_size_raw, 0) > 0)
    if userdata_part == 'userdata' and has_macos_part and explicit_ufs_part != 'userdata':
        sys.exit(f'{serial}: refusing to flash userdata on a dual-boot device (macos partition exists) without explicit EXTRA_KERNEL_ARGS ufs-part=userdata')
    if partition != userdata_manifest['partition_bytes']:
        sys.exit(f'{serial}: GPT partition-size:{userdata_part} ({partition}) disagrees with manifest partition_bytes ({userdata_manifest["partition_bytes"]})')
    if sparse_total_bytes != partition:
        sys.exit(f'USERDATA must cover the complete reported {userdata_part} partition')

effective_part = userdata_part or explicit_ufs_part

output.mkdir(parents=True, exist_ok=True)
previous_tags = {line[4:] for path in output.glob('*/header.txt')
                 for line in path.read_text(errors='replace').splitlines() if line.startswith('tag=')}
tag = 's' + secrets.token_hex(3)[:5]
while tag in previous_tags:
    tag = 's' + secrets.token_hex(3)[:5]
tagged_directory = tempfile.TemporaryDirectory(prefix='sheng-timed-boot-')
tagged = Path(tagged_directory.name) / image.name
(output / 'boot-attempt.json').write_text(json.dumps(dict(
    image=image.name, reader=reader.name, expected_tag=tag, partition=effective_part), indent=2) + '\n')
repack = [sys.executable, str(root / 'scripts/repack-sheng-boot.py'), str(image), str(tagged),
          '--kernel-arg', 'build-tag=' + tag]
if os.environ.get('CORE'):
    repack += ['--core', str(Path(os.environ['CORE']).resolve())]
if os.environ.get('AUTORESET_SECONDS'):
    seconds = int(os.environ['AUTORESET_SECONDS'])
    if seconds < 60 or seconds + 120 > limit:
        sys.exit('AUTORESET_SECONDS must be at least 60 and leave 120 seconds within the host wait')
    repack += ['--kernel-arg', f'autoreset={seconds}', '--kernel-arg', 'diag=1', '--kernel-arg', f'diag-export={seconds - 30}']
if os.environ.get('ADDON'):
    addon = Path(os.environ['ADDON']).resolve()
    with addon.open('rb') as source:
        if source.read(8) != b'NGPUADD2':
            sys.exit('ADDON must name a runtime addon')
    repack += ['--payload-file', str(addon) + '=EFI/UniXNU/Payloads/kernel.macho.gpuaddon']
for value in extra_args:
    repack += ['--kernel-arg', value]
if userdata_part is not None and explicit_ufs_part is None:
    repack += ['--kernel-arg', 'ufs-part=' + userdata_part]
subprocess.run(repack, check=True)

if userdata is not None:
    print(f'{serial}: writing the complete {partition}-byte {userdata_part} partition', flush=True)
    subprocess.run(['fastboot', '-s', serial, 'flash', userdata_part, str(userdata)], check=True, timeout=3600)

camera = Path(os.environ['CAMERA_FRAME']).resolve() if os.environ.get('CAMERA_FRAME') else None
camera_times = sorted(set(int(value) for value in os.environ.get('CAMERA_KEEP_SECONDS', '120 150 175').split())) if camera else []
if any(value <= 0 or value >= limit for value in camera_times):
    sys.exit('CAMERA_KEEP_SECONDS must fall within the test wait')
started = time.monotonic()
started_wall = time.time()


def capture_camera():
    while camera_times and time.monotonic() - started >= camera_times[0]:
        second = camera_times.pop(0)
        destination = output / f'{tag}-camera-{second}s.jpg'
        try:
            if camera.stat().st_mtime >= started_wall:
                shutil.copyfile(camera, destination)
                print(f'{serial}: retained camera frame {destination.name}', flush=True)
            else:
                print(f'{serial}: camera frame at {second}s is stale', flush=True)
        except OSError as error:
            print(f'{serial}: camera frame at {second}s unavailable: {error}', flush=True)


acknowledged = boot(tagged)
time.sleep(2)
wait_fastboot(limit, capture_camera if camera else None)
test_seconds = time.monotonic() - started
print(f'{serial}: test image returned after {test_seconds:.3f}s; collecting its log', flush=True)
reader_started = time.monotonic()
reader_acknowledged = boot(reader)
command = [sys.executable, str(root / 'scripts/read-sheng-log.py'), '--wait', '120', '--out', str(output), '--expected-tag', tag]
if effective_part is not None:
    command += ['--partition', effective_part]
if os.environ.get('PORT'):
    command += ['--port', os.environ['PORT']]
try:
    result = subprocess.run(command, timeout=270).returncode
except subprocess.TimeoutExpired:
    result = 124
    print('log retrieval exceeded 270s; waiting for the reader return timer', flush=True)
wait_fastboot(330)
header_fresh = any(('tag=' + tag) in path.read_text(errors='replace').splitlines() for path in output.glob('*/header.txt'))
checkpoint_fresh = any(('tag=' + tag) in path.read_text(errors='replace').splitlines() for path in output.glob('*/startup-checkpoint.txt'))
fresh = header_fresh or checkpoint_fresh
if result == 0 and not fresh:
    result = 3
    print(f'{serial}: the capture does not carry test tag {tag}; this boot is unqualified', flush=True)
(output / 'cycle.json').write_text(json.dumps(dict(
    image=image.name, reader=reader.name, partition=effective_part, boot_acknowledged=acknowledged,
    expected_tag=tag, fresh_log=fresh, header_fresh=header_fresh, checkpoint_fresh=checkpoint_fresh,
    test_seconds=round(test_seconds, 3), reader_acknowledged=reader_acknowledged,
    reader_seconds=round(time.monotonic() - reader_started, 3),
    reader_exit=result, final_fastboot=True), indent=2) + '\n')
print(f'{serial}: returned to fastboot; log reader exit={result}', flush=True)
tagged_directory.cleanup()
sys.exit(result)
PY
