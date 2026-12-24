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
CHUNK_TYPE_CRC32 = 0xCAC4
STRICT_UINT_RE = re.compile(r'^(?:0|[1-9][0-9]*|0[xX][0-9a-fA-F]+)$')
SHA256_HEX_RE = re.compile(r'^[0-9a-f]{64}$')
TRANSPORT_ERR_RE = re.compile(
    r'(?:^fastboot:[ \t]*error:|device[ \t]+not[ \t]+found|no[ \t]+such[ \t]+device|'
    r'status[ \t]+read[ \t]+failed|failed[ \t]+to[ \t]+write|usb[ \t]+(?:error|write|read|transfer|reset|disconnect|failed)|'
    r'protocol[ \t]+fault)',
    re.I,
)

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
    if any(ch.isspace() for ch in value):
        sys.exit(f'EXTRA_KERNEL_ARGS token must not contain whitespace: {value!r}')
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

addon = Path(os.environ['ADDON']).resolve() if os.environ.get('ADDON') else None
if addon is not None and not addon.is_file():
    sys.exit('ADDON must name an existing runtime addon')

# Validate camera timing BEFORE any device write.
camera = Path(os.environ['CAMERA_FRAME']).resolve() if os.environ.get('CAMERA_FRAME') else None
try:
    camera_times = sorted(set(int(value) for value in os.environ.get('CAMERA_KEEP_SECONDS', '120 150 175').split())) if camera else []
except ValueError as exc:
    sys.exit(f'CAMERA_KEEP_SECONDS must be integers: {exc}')
if any(value <= 0 or value >= limit for value in camera_times):
    sys.exit('CAMERA_KEEP_SECONDS must fall within the test wait')


def parse_strict_uint(raw, label):
    if raw is None or not STRICT_UINT_RE.match(raw):
        sys.exit(f'invalid {label} value {raw!r}')
    return int(raw, 16) if raw.lower().startswith('0x') else int(raw, 10)


def parse_json_no_dups(text, label):
    def hook(pairs):
        obj = {}
        for k, v in pairs:
            if k in obj:
                raise ValueError(f'duplicate JSON key {k!r}')
            obj[k] = v
        return obj
    try:
        data = json.loads(text, object_pairs_hook=hook)
    except ValueError as exc:
        sys.exit(f'invalid {label}: {exc}')
    if not isinstance(data, dict):
        sys.exit(f'{label} must be a JSON object')
    return data


def load_userdata_manifest(sparse_path):
    explicit = os.environ.get('USERDATA_MANIFEST', '').strip()
    if explicit:
        candidate = Path(explicit).resolve()
        if not candidate.is_file():
            sys.exit(f'USERDATA_MANIFEST not found: {candidate}')
        try:
            text = candidate.read_text()
        except OSError as exc:
            sys.exit(f'invalid USERDATA manifest {candidate}: {exc}')
        return candidate, parse_json_no_dups(text, f'USERDATA manifest {candidate}')
    raw_candidates = [
        sparse_path.with_suffix('.json'),
        sparse_path.parent / (sparse_path.name + '.json'),
    ]
    found = []
    seen = set()
    for candidate in raw_candidates:
        resolved = candidate.resolve()
        if resolved in seen or not resolved.is_file():
            continue
        seen.add(resolved)
        try:
            text = resolved.read_text()
        except OSError as exc:
            sys.exit(f'invalid USERDATA manifest {resolved}: {exc}')
        found.append((resolved, parse_json_no_dups(text, f'USERDATA manifest {resolved}')))
    if not found:
        sys.exit('USERDATA requires a matching image manifest JSON (set USERDATA_MANIFEST or place <image>.json beside USERDATA)')
    if len(found) > 1:
        first_path, first_data = found[0]
        for other_path, other_data in found[1:]:
            if other_data != first_data:
                sys.exit(f'conflicting USERDATA manifests found ({first_path.name} vs {other_path.name}); set USERDATA_MANIFEST explicitly')
    return found[0]


def parse_shngroot_block0(block0, total_bytes):
    if len(block0) != 4096 or block0[:8] != b'SHNGROOT':
        sys.exit('USERDATA block 0 does not carry a SHNGROOT manifest')
    version, count, image_bytes = struct.unpack_from('<IIQ', block0, 8)
    if not ((version == 1 and 1 <= count <= 4) or (version == 2 and 1 <= count <= 8)):
        sys.exit(f'USERDATA SHNGROOT manifest has invalid version/count ({version}/{count})')
    if hashlib.sha256(block0[:4064]).digest() != block0[4064:4096]:
        sys.exit('USERDATA SHNGROOT manifest SHA-256 mismatch')
    if image_bytes < 4096 or (image_bytes & 4095) != 0 or image_bytes > total_bytes:
        sys.exit(f'USERDATA SHNGROOT image_bytes ({image_bytes}) invalid for sparse partition size ({total_bytes})')
    entries = []
    seen_names = set()
    window_count = 0
    object_count = 0
    ranges = []
    for index in range(count):
        raw_entry = block0[24 + 128 * index : 24 + 128 * (index + 1)]
        name_field = raw_entry[:32]
        nul = name_field.find(b'\x00')
        if nul <= 0:
            sys.exit(f'USERDATA SHNGROOT entry {index} has empty or unterminated name')
        if not all(0x20 <= b <= 0x7e for b in name_field[:nul]):
            sys.exit(f'USERDATA SHNGROOT entry {index} has non-printable ASCII name')
        name = name_field[:nul].decode('ascii')
        if name in seen_names:
            sys.exit(f'USERDATA SHNGROOT has duplicate entry name {name!r}')
        seen_names.add(name)
        offset, size, sector_size, flags = struct.unpack_from('<QQII', raw_entry, 32)
        entry_sha = raw_entry[56:88]
        is_window = (sector_size == 512 and flags == 1)
        is_object = (version == 2 and sector_size == 4096 and flags == 3)
        if not (is_window or is_object):
            sys.exit(f'USERDATA SHNGROOT entry {name!r} has invalid sector_size/flags ({sector_size}/{flags})')
        if is_window:
            window_count += 1
        else:
            object_count += 1
        if window_count > 4 or object_count > 4:
            sys.exit('USERDATA SHNGROOT exceeds maximum window/object count')
        if (offset & 4095) != 0 or offset < 4096 or size == 0 or (is_window and (size & 511) != 0):
            sys.exit(f'USERDATA SHNGROOT entry {name!r} has unaligned offset/size ({offset}/{size})')
        aligned_size = (size + 4095) & ~4095
        if offset >= image_bytes or aligned_size > image_bytes - offset:
            sys.exit(f'USERDATA SHNGROOT entry {name!r} exceeds image_bytes ({offset}+{aligned_size} > {image_bytes})')
        end_aligned = offset + aligned_size
        for prev_start, prev_end in ranges:
            if offset < prev_end and prev_start < end_aligned:
                sys.exit(f'USERDATA SHNGROOT entry {name!r} overlaps another entry')
        ranges.append((offset, end_aligned))
        entries.append((name, offset, size, entry_sha, is_window))
    window_names = {name for name, _, _, _, is_win in entries if is_win}
    if not {'OS', 'SystemOS'}.issubset(window_names):
        sys.exit(f'USERDATA SHNGROOT missing required OS/SystemOS windows (found {sorted(window_names)})')
    return image_bytes, entries


def sha256_file_with_stat(path):
    h = hashlib.sha256()
    flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0)
    fd = os.open(str(path), flags)
    try:
        st = os.fstat(fd)
        with os.fdopen(fd, 'rb', closefd=False) as f:
            while True:
                b = f.read(1024 * 1024)
                if not b:
                    break
                h.update(b)
    finally:
        os.close(fd)
    return (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns), h.hexdigest()


def inspect_sparse_root_image(sparse_path):
    file_hasher = hashlib.sha256()
    with sparse_path.open('rb') as source:
        st = os.fstat(source.fileno())
        file_size = st.st_size
        header = source.read(28)
        if len(header) != 28:
            sys.exit('USERDATA has no Android sparse header')
        file_hasher.update(header)
        magic, major, _, file_hdr_sz, chunk_hdr_sz, block_sz, total_blocks, total_chunks, _ = struct.unpack('<I4H4I', header)
        if magic != 0xed26ff3a or major != 1 or file_hdr_sz < 28 or chunk_hdr_sz < 12 or block_sz != 4096 or total_blocks == 0 or total_chunks == 0:
            sys.exit('USERDATA has an invalid Android sparse header (expected v1, 4096-byte blocks)')
        if file_hdr_sz > file_size:
            sys.exit('USERDATA sparse header exceeds file size')
        if file_hdr_sz > 28:
            extra_hdr = source.read(file_hdr_sz - 28)
            if len(extra_hdr) != file_hdr_sz - 28:
                sys.exit('USERDATA sparse header truncated')
            file_hasher.update(extra_hdr)

        total_bytes = block_sz * total_blocks
        out_pos = 0
        blocks_seen = 0
        block0 = None
        image_bytes = None
        entries = None
        entry_hashers = None
        image_hasher = hashlib.sha256()

        def feed_span(start_off, data_bytes):
            nonlocal block0, image_bytes, entries, entry_hashers
            end_off = start_off + len(data_bytes)
            if block0 is None:
                if start_off != 0 or len(data_bytes) < 4096:
                    sys.exit('USERDATA sparse image block 0 must be a complete 4096-byte block')
                block0 = bytes(data_bytes[:4096])
                image_bytes, entries = parse_shngroot_block0(block0, total_bytes)
                entry_hashers = [hashlib.sha256() for _ in entries]
            mv = memoryview(data_bytes)
            if start_off < image_bytes:
                take = min(end_off, image_bytes) - start_off
                image_hasher.update(mv[:take])
            if end_off > image_bytes:
                tail_start = max(start_off, image_bytes) - start_off
                tail = mv[tail_start:]
                if any(tail):
                    sys.exit('USERDATA sparse image has non-zero trailing RAW bytes after image_bytes')
            for idx, (_, e_off, e_size, _, _) in enumerate(entries):
                e_end = e_off + e_size
                ov_start = max(start_off, e_off)
                ov_end = min(end_off, e_end)
                if ov_start < ov_end:
                    entry_hashers[idx].update(mv[ov_start - start_off : ov_end - start_off])

        STREAM_CHUNK = 1024 * 1024
        for chunk_idx in range(total_chunks):
            chunk_hdr = source.read(chunk_hdr_sz)
            if len(chunk_hdr) != chunk_hdr_sz:
                sys.exit(f'USERDATA sparse image truncated at chunk {chunk_idx} header')
            file_hasher.update(chunk_hdr)
            ctype, _, chunk_blocks, total_sz = struct.unpack_from('<2H2I', chunk_hdr, 0)
            if total_sz < chunk_hdr_sz:
                sys.exit(f'USERDATA sparse chunk {chunk_idx} has invalid total_sz {total_sz}')
            payload_sz = total_sz - chunk_hdr_sz
            if ctype == CHUNK_TYPE_RAW:
                expected_payload = chunk_blocks * block_sz
                if chunk_blocks == 0 or payload_sz != expected_payload:
                    sys.exit(f'USERDATA sparse RAW chunk {chunk_idx} size mismatch ({payload_sz} != {expected_payload})')
                remaining = payload_sz
                while remaining > 0:
                    want = min(remaining, STREAM_CHUNK)
                    buf = source.read(want)
                    if len(buf) != want:
                        sys.exit(f'USERDATA sparse image truncated inside RAW chunk {chunk_idx}')
                    file_hasher.update(buf)
                    feed_span(out_pos, buf)
                    out_pos += want
                    remaining -= want
                blocks_seen += chunk_blocks
            elif ctype == CHUNK_TYPE_FILL:
                if chunk_blocks == 0 or payload_sz != 4:
                    sys.exit(f'USERDATA sparse FILL chunk {chunk_idx} has invalid payload size {payload_sz}')
                fill_word = source.read(4)
                if len(fill_word) != 4:
                    sys.exit(f'USERDATA sparse image truncated inside FILL chunk {chunk_idx}')
                file_hasher.update(fill_word)
                if chunk_idx == 0:
                    sys.exit('USERDATA sparse image block 0 must be a raw SHNGROOT manifest block')
                span_bytes = chunk_blocks * block_sz
                if out_pos + span_bytes > image_bytes and fill_word != b'\x00\x00\x00\x00':
                    sys.exit(f'USERDATA sparse FILL chunk {chunk_idx} writes non-zero trailing data after image_bytes')
                if out_pos < image_bytes:
                    need = min(span_bytes, image_bytes - out_pos)
                    fill_block = fill_word * 1024
                    fill_chunk = fill_block * 256
                    cursor = out_pos
                    rem = need
                    while rem > 0:
                        if rem >= len(fill_chunk):
                            feed_span(cursor, fill_chunk)
                            cursor += len(fill_chunk)
                            rem -= len(fill_chunk)
                        else:
                            piece = (fill_word * ((rem + 3) // 4))[:rem]
                            feed_span(cursor, piece)
                            cursor += rem
                            rem = 0
                out_pos += span_bytes
                blocks_seen += chunk_blocks
            elif ctype == CHUNK_TYPE_DONT_CARE:
                sys.exit(f'USERDATA whole-partition sparse image must not contain DONT_CARE chunk {chunk_idx}')
            elif ctype == CHUNK_TYPE_CRC32:
                sys.exit(f'USERDATA sparse image contains unsupported CRC32 chunk {chunk_idx}')
            else:
                sys.exit(f'USERDATA sparse image has unsupported chunk type {ctype:#x}')

        if blocks_seen != total_blocks:
            sys.exit(f'USERDATA sparse chunk blocks ({blocks_seen}) != header total_blocks ({total_blocks})')
        if source.tell() != file_size:
            sys.exit(f'USERDATA sparse image has trailing unparsed bytes ({file_size - source.tell()})')

    for idx, (name, _, _, expected_sha, _) in enumerate(entries):
        if entry_hashers[idx].digest() != expected_sha:
            sys.exit(f'USERDATA SHNGROOT entry {name!r} payload SHA-256 mismatch')

    stat_id = (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)
    return total_bytes, image_bytes, hashlib.sha256(block0).hexdigest(), image_hasher.hexdigest(), entries, stat_id, file_hasher.hexdigest()


def check_no_output_collision(input_paths, out_dir):
    out_files = [
        out_dir / 'boot-attempt.json',
        out_dir / 'cycle.json',
        out_dir / 'last-raw.gz',
        out_dir / 'last-decoded.txt',
    ]
    for inp in input_paths:
        if inp is None:
            continue
        inp_res = inp.resolve()
        inp_st = inp_res.stat() if inp_res.exists() else None
        for out_f in out_files:
            out_res = out_f.resolve()
            if inp_res == out_res or (sys.platform == 'darwin' and str(inp_res).lower() == str(out_res).lower()):
                sys.exit(f'refusing path collision between input {inp_res} and runner output {out_res}')
            if inp_st is not None and out_res.exists():
                out_st = out_res.stat()
                if (inp_st.st_dev, inp_st.st_ino) == (out_st.st_dev, out_st.st_ino):
                    sys.exit(f'refusing inode collision between input {inp_res} and runner output {out_res}')


def snapshot_userdata_private(src_path):
    """Copy USERDATA into a private 0700 temp dir as a 0400 snapshot so external replacement cannot alter what is flashed."""
    snap_dir = tempfile.TemporaryDirectory(prefix='sheng-verified-userdata-')
    os.chmod(snap_dir.name, 0o700)
    snap_path = Path(snap_dir.name) / 'verified-userdata.sparse'
    h = hashlib.sha256()
    src_fd = os.open(str(src_path), os.O_RDONLY)
    try:
        dst_fd = os.open(str(snap_path), os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        try:
            with os.fdopen(src_fd, 'rb', closefd=False) as rf, os.fdopen(dst_fd, 'wb', closefd=False) as wf:
                while True:
                    chunk = rf.read(4 * 1024 * 1024)
                    if not chunk:
                        break
                    h.update(chunk)
                    wf.write(chunk)
                wf.flush()
                os.fsync(dst_fd)
        finally:
            os.close(dst_fd)
    finally:
        os.close(src_fd)
    os.chmod(snap_path, 0o400)
    # Lock down the private snapshot directory to 0500 (read+traverse only) to prevent
    # directory-entry unlink/rename swaps while flashing; restored to 0700 only during cleanup.
    # Note: host security model assumes no hostile root or same-UID process modifying permissions.
    os.chmod(snap_dir.name, 0o500)
    return snap_dir, snap_path, h.hexdigest()


userdata_manifest = None
sparse_total_bytes = None
userdata_stat_id = None
userdata_file_sha = None
manifest_path = None
userdata_snap_dir = None
userdata_snap_path = None
if userdata is not None:
    manifest_path, userdata_manifest = load_userdata_manifest(userdata)
    check_no_output_collision([userdata, manifest_path, image, reader, addon, camera], output)
    userdata_snap_dir, userdata_snap_path, _snap_copy_sha = snapshot_userdata_private(userdata)
    manifest_part = userdata_manifest.get('partition')
    if manifest_part not in VALID_PARTITIONS:
        sys.exit(f'USERDATA manifest {manifest_path} missing valid partition field (got {manifest_part!r})')
    if manifest_part != userdata_part:
        sys.exit(f'target conflict: USERDATA_PART={userdata_part} disagrees with image manifest partition={manifest_part}')
    if 'ufs_part_arg' in userdata_manifest:
        manifest_ufs_arg = userdata_manifest['ufs_part_arg']
        if not isinstance(manifest_ufs_arg, str) or manifest_ufs_arg != f'ufs-part={userdata_part}':
            sys.exit(f'target conflict: USERDATA manifest ufs_part_arg={manifest_ufs_arg!r} disagrees with USERDATA_PART={userdata_part}')
    manifest_part_bytes = userdata_manifest.get('partition_bytes')
    manifest_image_bytes = userdata_manifest.get('image_bytes')
    if not isinstance(manifest_part_bytes, int) or isinstance(manifest_part_bytes, bool) or manifest_part_bytes <= 0 or manifest_part_bytes % 4096 != 0:
        sys.exit(f'USERDATA manifest {manifest_path} has invalid partition_bytes={manifest_part_bytes!r}')
    if not isinstance(manifest_image_bytes, int) or isinstance(manifest_image_bytes, bool) or manifest_image_bytes <= 0 or manifest_image_bytes > manifest_part_bytes:
        sys.exit(f'USERDATA manifest {manifest_path} has invalid image_bytes={manifest_image_bytes!r}')
    expected_manifest_sha = userdata_manifest.get('manifest_sha256')
    if not isinstance(expected_manifest_sha, str) or not SHA256_HEX_RE.match(expected_manifest_sha.lower()):
        sys.exit(f'USERDATA manifest {manifest_path} missing valid manifest_sha256')
    expected_image_sha = None
    if 'image_sha256' in userdata_manifest:
        expected_image_sha = userdata_manifest['image_sha256']
        if not isinstance(expected_image_sha, str) or not SHA256_HEX_RE.match(expected_image_sha.lower()):
            sys.exit(f'USERDATA manifest {manifest_path} has invalid image_sha256')
    (sparse_total_bytes, shngroot_image_bytes, block0_sha, expanded_image_sha,
     shngroot_entries, userdata_stat_id, userdata_file_sha) = inspect_sparse_root_image(userdata_snap_path)
    if _snap_copy_sha != userdata_file_sha:
        sys.exit('USERDATA private snapshot SHA-256 changed between copy and inspection; aborting fail-closed')
    if sparse_total_bytes != manifest_part_bytes:
        sys.exit(f'size conflict: sparse image covers {sparse_total_bytes} bytes but manifest partition_bytes is {manifest_part_bytes}')
    if shngroot_image_bytes != manifest_image_bytes:
        sys.exit(f'manifest conflict: SHNGROOT image_bytes ({shngroot_image_bytes}) != manifest image_bytes ({manifest_image_bytes})')
    if expected_manifest_sha.lower() != block0_sha:
        sys.exit('manifest conflict: SHNGROOT block 0 SHA-256 disagrees with manifest_sha256')
    if expected_image_sha is not None and expected_image_sha.lower() != expanded_image_sha:
        sys.exit('manifest conflict: expanded root image SHA-256 disagrees with image_sha256')
    def check_manifest_entries(key, bin_map):
        if key not in userdata_manifest:
            return
        j_items = userdata_manifest[key]
        if not isinstance(j_items, list):
            sys.exit(f'USERDATA manifest {manifest_path} {key} must be a list')
        seen_names = set()
        for item in j_items:
            if not isinstance(item, dict) or not isinstance(item.get('name'), str) or item['name'] not in bin_map:
                sys.exit(f'USERDATA manifest {manifest_path} {key} entry conflicts with SHNGROOT: {item!r}')
            nm = item['name']
            if nm in seen_names:
                sys.exit(f'USERDATA manifest {manifest_path} {key} has duplicate entry name {nm!r}')
            seen_names.add(nm)
            b_off, b_sz, b_sha_hex = bin_map[nm]
            if 'offset' not in item or 'size' not in item:
                sys.exit(f'USERDATA manifest {manifest_path} {key} entry {nm!r} missing required offset/size')
            j_off, j_sz = item['offset'], item['size']
            if isinstance(j_off, bool) or not isinstance(j_off, int) or isinstance(j_sz, bool) or not isinstance(j_sz, int):
                sys.exit(f'USERDATA manifest {manifest_path} {key} entry {nm!r} offset/size must be integers')
            if j_off != b_off or j_sz != b_sz:
                sys.exit(f'USERDATA manifest {manifest_path} {key} entry {nm!r} geometry disagrees with SHNGROOT')
            sha_keys_present = [k for k in ('sha256', 'payload_sha256') if k in item]
            if not sha_keys_present:
                sys.exit(f'USERDATA manifest {manifest_path} {key} entry {nm!r} missing required sha256/payload_sha256')
            for sha_key in sha_keys_present:
                j_sha = item[sha_key]
                if not isinstance(j_sha, str) or not SHA256_HEX_RE.match(j_sha.lower()) or j_sha.lower() != b_sha_hex:
                    sys.exit(f'USERDATA manifest {manifest_path} {key} entry {nm!r} {sha_key} disagrees with SHNGROOT')
        if seen_names != set(bin_map.keys()):
            sys.exit(f'USERDATA manifest {manifest_path} {key} set {sorted(seen_names)} disagrees with SHNGROOT {sorted(bin_map.keys())}')

    bin_wins = {name: (off, sz, sha.hex()) for name, off, sz, sha, is_win in shngroot_entries if is_win}
    bin_objs = {name: (off, sz, sha.hex()) for name, off, sz, sha, is_win in shngroot_entries if not is_win}
    check_manifest_entries('windows', bin_wins)
    check_manifest_entries('objects', bin_objs)
else:
    check_no_output_collision([image, reader, addon, camera], output)

maximum = tomllib.loads((root / 'board.toml').read_text())['bootimg']['image']['ramdisk_max_bytes']
def validate_boot_image(candidate, max_ramdisk):
    c_size = candidate.stat().st_size
    with candidate.open('rb') as source:
        header = source.read(1584)
    if len(header) < 48 or header[:8] != b'ANDROID!':
        sys.exit(f'{candidate}: require an Android boot image')
    hdr_ver = struct.unpack_from('<I', header, 40)[0]
    if hdr_ver == 4:
        if len(header) < 1584:
            sys.exit(f'{candidate}: truncated v4 boot header ({len(header)} < 1584)')
        kernel_size, ramdisk_size, _os_ver, header_size = struct.unpack_from('<4I', header, 8)
        signature_size = struct.unpack_from('<I', header, 1580)[0]
        page = 4096
        if header_size != 1584:
            sys.exit(f'{candidate}: invalid v4 boot header_size {header_size} (expected 1584)')
        if kernel_size == 0:
            sys.exit(f'{candidate}: v4 boot image has empty kernel_size')
        align = lambda sz: (sz + page - 1) // page * page
        min_len = page + align(kernel_size) + align(ramdisk_size) + align(signature_size)
        if c_size < min_len:
            sys.exit(f'{candidate}: truncated v4 boot image ({c_size} < {min_len})')
    elif hdr_ver == 0:
        kernel_size, _, ramdisk_size, _, second_size, _, _, page, _, _ = struct.unpack_from('<10I', header, 8)
        if page < 2048 or (page & (page - 1)) != 0:
            sys.exit(f'{candidate}: invalid v0 boot page size {page}')
        if kernel_size == 0:
            sys.exit(f'{candidate}: v0 boot image has empty kernel_size')
        align = lambda sz: (sz + page - 1) // page * page
        min_len = page + align(kernel_size) + align(ramdisk_size) + align(second_size)
        if c_size < min_len:
            sys.exit(f'{candidate}: truncated v0 boot image ({c_size} < {min_len})')
    else:
        sys.exit(f'{candidate}: sheng unattended tests require boot header v0 or v4 (got v{hdr_ver})')
    if ramdisk_size > max_ramdisk:
        sys.exit(f'{candidate}: encoded ramdisk exceeds the {max_ramdisk}-byte sheng limit')


for candidate in (image, reader):
    validate_boot_image(candidate, maximum)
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


def getvar_status(name):
    result = subprocess.run(['fastboot', '-s', serial, 'getvar', name],
                            capture_output=True, text=True, timeout=15)
    lines = (result.stdout + '\n' + result.stderr).splitlines()
    line_re = re.compile(r'^(?:\(bootloader\)[ \t]+)?' + re.escape(name) + r':[ \t]*([^\r\n]*?)[ \t]*$')
    absent_var_re = re.compile(
        r'^(?:\(bootloader\)[ \t]+)?' + re.escape(name) + r':[ \t]*(?:not[ \t]+found|does[ \t]+not[ \t]+exist)[ \t]*$',
        re.I,
    )
    # Require explicit partition-not-found bound to the queried variable name (never accept generic
    # 'Variable not found' or unbound FAILED lines as proof that a GPT partition does not exist).
    remote_absent_re = re.compile(
        r'^(?:\(bootloader\)[ \t]+)?getvar:' + re.escape(name) + r'[ \t]+FAILED[ \t]*\(remote:[ \t]*'
        r'(?:Partition[ \t]+not[ \t]+found|No[ \t]+such[ \t]+partition)[ \t]*\)$',
        re.I,
    )
    failed_any_re = re.compile(r'\bFAILED\b', re.I)
    matches = []
    saw_transport_err = False
    saw_remote_absent = False
    saw_other_error = False
    for raw_line in lines:
        line = raw_line.rstrip('\r').strip()
        if not line:
            continue
        if TRANSPORT_ERR_RE.search(line):
            saw_transport_err = True
        if remote_absent_re.match(line) or absent_var_re.match(line):
            saw_remote_absent = True
            continue
        if failed_any_re.search(line):
            saw_other_error = True
            continue
        m = line_re.match(line)
        if m:
            matches.append(m.group(1))
    if saw_transport_err or saw_other_error:
        return ('error', f'transport/device/remote error querying {name}: {lines!r}')
    if saw_remote_absent and len(matches) > 0:
        return ('error', f'conflicting value and absent response for {name}: {lines!r}')
    if len(matches) > 1:
        return ('error', f'duplicate values for {name}: {matches!r}')
    if result.returncode == 0 and len(matches) == 1 and not saw_remote_absent:
        val = matches[0]
        if not val or any(ch.isspace() for ch in val):
            return ('error', f'invalid/empty/whitespace value for {name}: {val!r}')
        return ('ok', val)
    if saw_remote_absent and len(matches) == 0 and result.returncode in (0, 1):
        return ('absent', None)
    return ('error', f'rc={result.returncode} output={lines!r}')


def check_getvar_all_uniqueness(target_part, target_size, macos_expected_size):
    """Require getvar all to succeed and prove unique, consistent partition-size entries for target (and macos)."""
    result = subprocess.run(['fastboot', '-s', serial, 'getvar', 'all'],
                            capture_output=True, text=True, timeout=20)
    lines = (result.stdout + '\n' + result.stderr).splitlines()
    if result.returncode != 0:
        sys.exit(f'{serial}: getvar all failed (rc={result.returncode}); cannot verify GPT uniqueness: {lines!r}')
    if any(TRANSPORT_ERR_RE.search(l) or re.search(r'\bFAILED\b', l) for l in lines):
        sys.exit(f'{serial}: error reported during getvar all: {lines!r}')
    ps_re = re.compile(r'^(?:\(bootloader\)[ \t]+)?partition-size:([^:\s]+):[ \t]*([^\r\n]*?)[ \t]*$')
    seen = {}
    for raw_line in lines:
        m = ps_re.match(raw_line.rstrip('\r').strip())
        if not m:
            continue
        pname, pval = m.group(1), m.group(2)
        seen.setdefault(pname, []).append(pval)
    if not seen:
        sys.exit(f'{serial}: getvar all returned no partition-size entries; cannot verify GPT uniqueness')
    if target_part not in seen:
        sys.exit(f'{serial}: getvar all omitted target partition-size:{target_part}; refusing fail-closed')
    if len(seen[target_part]) != 1:
        sys.exit(f'{serial}: duplicate GPT partition-size:{target_part} in getvar all: {seen[target_part]!r}')
    all_sz = parse_strict_uint(seen[target_part][0], f'getvar all partition-size:{target_part}')
    if all_sz != target_size:
        sys.exit(f'{serial}: inconsistent partition-size:{target_part} ({target_size} vs getvar all {all_sz})')
    pt_re = re.compile(r'^(?:\(bootloader\)[ \t]+)?partition-type:([^:\s]+):[ \t]*([^\r\n]*?)[ \t]*$')
    seen_types = {m.group(1) for raw_line in lines if (m := pt_re.match(raw_line.rstrip('\r').strip()))}
    if macos_expected_size is not None and 'macos' not in seen:
        sys.exit(f'{serial}: getvar all omitted confirmed partition-size:macos; refusing fail-closed')
    if macos_expected_size is None and 'macos' in seen_types:
        sys.exit(f'{serial}: partition-size:macos reported absent on direct query but partition-type:macos present in getvar all')
    if 'macos' in seen:
        if len(seen['macos']) != 1:
            sys.exit(f'{serial}: duplicate GPT partition-size:macos in getvar all: {seen["macos"]!r}')
        all_macos_sz = parse_strict_uint(seen['macos'][0], 'getvar all partition-size:macos')
        if all_macos_sz <= 0:
            sys.exit(f'{serial}: invalid zero partition-size:macos in getvar all')
        if macos_expected_size is not None and all_macos_sz != macos_expected_size:
            sys.exit(f'{serial}: inconsistent partition-size:macos ({macos_expected_size} vs getvar all {all_macos_sz})')
        if macos_expected_size is None:
            sys.exit(f'{serial}: partition-size:macos absent on direct query but present in getvar all ({all_macos_sz})')


def getvar(name, required=True):
    status, val = getvar_status(name)
    if status == 'ok':
        return val
    if required:
        raise SystemExit(f'{serial}: fastboot did not report {name} ({status}: {val})')
    return None


def read_slot_a_retries():
    slot = getvar('current-slot', required=True)
    if slot != 'a':
        raise SystemExit(f'{serial}: refusing to set slot {slot!r} active or boot from it; only slot a is permitted')
    retry_raw = getvar('slot-retry-count:a', required=True)
    return parse_strict_uint(retry_raw, 'slot-retry-count:a')


def ensure_slot_a_ready():
    retries = read_slot_a_retries()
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
# Validate slot a and slot-retry-count:a BEFORE any whole-partition flash.
read_slot_a_retries()
if userdata is not None:
    if getvar('product') != 'sheng':
        sys.exit('USERDATA requires the sheng product')
    part_status, part_size_raw = getvar_status('partition-size:' + userdata_part)
    if part_status != 'ok':
        sys.exit(f'{serial}: target GPT partition {userdata_part} unavailable ({part_status}: {part_size_raw})')
    partition = parse_strict_uint(part_size_raw, f'partition-size:{userdata_part}')
    if partition <= 0:
        sys.exit(f'{serial}: target GPT partition {userdata_part} reported invalid size {partition}')
    if userdata_part == 'macos':
        macos_expected_size = partition
    else:
        macos_status, macos_size_raw = getvar_status('partition-size:macos')
        if macos_status == 'error':
            sys.exit(f'{serial}: failed to query partition-size:macos ({macos_size_raw}); refusing to flash {userdata_part} fail-closed')
        if macos_status == 'ok':
            macos_sz = parse_strict_uint(macos_size_raw, 'partition-size:macos')
            if macos_sz <= 0:
                sys.exit(f'{serial}: partition-size:macos reported invalid zero size ({macos_size_raw}); refusing fail-closed')
            macos_expected_size = macos_sz
            if explicit_ufs_part != 'userdata':
                sys.exit(f'{serial}: refusing to flash userdata on a dual-boot device (macos partition exists) without explicit EXTRA_KERNEL_ARGS ufs-part=userdata')
        else:
            macos_expected_size = None
    check_getvar_all_uniqueness(userdata_part, partition, macos_expected_size)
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
# Use fixed, mutually distinct temp filenames so an input named 'effective-ufs-part.txt' cannot collide.
tagged = Path(tagged_directory.name) / 'boot-tagged.img'
if addon is not None:
    with addon.open('rb') as source:
        if source.read(8) != b'NGPUADD2':
            sys.exit('ADDON must name a runtime addon')
effective_part_file = Path(tagged_directory.name) / 'effective-ufs-part.txt'
repack = [sys.executable, str(root / 'scripts/repack-sheng-boot.py'), str(image), str(tagged),
          '--kernel-arg', 'build-tag=' + tag, '--write-effective-part', str(effective_part_file)]
if os.environ.get('CORE'):
    repack += ['--core', str(Path(os.environ['CORE']).resolve())]
if os.environ.get('AUTORESET_SECONDS'):
    seconds = int(os.environ['AUTORESET_SECONDS'])
    if seconds < 60 or seconds + 120 > limit:
        sys.exit('AUTORESET_SECONDS must be at least 60 and leave 120 seconds within the host wait')
    repack += ['--kernel-arg', f'autoreset={seconds}', '--kernel-arg', 'diag=1', '--kernel-arg', f'diag-export={seconds - 30}']
if addon is not None:
    repack += ['--payload-file', str(addon) + '=EFI/UniXNU/Payloads/kernel.macho.gpuaddon']
for value in extra_args:
    repack += ['--kernel-arg', value]
if userdata_part is not None and explicit_ufs_part is None:
    repack += ['--kernel-arg', 'ufs-part=' + userdata_part]
subprocess.run(repack, check=True)
if not effective_part_file.is_file():
    sys.exit('repack did not write required effective-ufs-part.txt; aborting fail-closed')
repacked_part = effective_part_file.read_text().strip()
if repacked_part:
    if repacked_part not in VALID_PARTITIONS:
        sys.exit(f'repacked boot image reported invalid ufs-part={repacked_part!r}')
    if effective_part is not None and repacked_part != effective_part:
        sys.exit(f'repacked boot image ufs-part={repacked_part} disagrees with target {effective_part}')
    effective_part = repacked_part
elif effective_part is not None:
    sys.exit(f'repacked boot image omitted ufs-part despite required target {effective_part}; aborting fail-closed')
validate_boot_image(tagged, maximum)
(output / 'boot-attempt.json').write_text(json.dumps(dict(
    image=image.name, reader=reader.name, expected_tag=tag, partition=effective_part), indent=2) + '\n')

if userdata is not None:
    cur_stat_id, cur_file_sha = sha256_file_with_stat(userdata_snap_path)
    if cur_stat_id != userdata_stat_id or cur_file_sha != userdata_file_sha:
        sys.exit('verified USERDATA snapshot changed before flash; aborting with zero device writes')
    print(f'{serial}: writing the complete {partition}-byte {userdata_part} partition', flush=True)
    subprocess.run(['fastboot', '-s', serial, 'flash', userdata_part, str(userdata_snap_path)], check=True, timeout=3600)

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
if userdata_snap_dir is not None:
    try:
        os.chmod(userdata_snap_dir.name, 0o700)
    except OSError:
        pass
    userdata_snap_dir.cleanup()
sys.exit(result)
PY
