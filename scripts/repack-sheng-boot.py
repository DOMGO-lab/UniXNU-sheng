#!/usr/bin/env python3
"""Change XNU arguments and fit a sheng boot payload to its boot partition (v0 and v4 boot images).

repack-sheng-boot.py INPUT OUTPUT --kernel-arg autoreset=480
repack-sheng-boot.py INPUT OUTPUT --remove-arg data-reset --partition-bytes 201326592
repack-sheng-boot.py INPUT OUTPUT --payload-file ADDON=EFI/UniXNU/Payloads/kernel.macho.gpuaddon
"""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import tomllib
import zlib

MIB = 1024 * 1024
V4_PAGE = 4096
V4_HEADER_SIZE = 1584
BOOTSHIM_PAYLOAD_OFFSET = 0x300150  # BootShim (0x150) + UEFI FD (0x300000)
VALID_UFS_PARTS = ('userdata', 'macos')


def run(*command):
    subprocess.run([str(value) for value in command], check=True)


def verify_xnu_toml(text, added=(), removed=()):
    """Parse full TOML, check required/removed args on every XNU entry, and return unique ufs-part (or None)."""
    parsed = tomllib.loads(text)
    xnu_entries = [e for e in parsed.get('entry', []) if isinstance(e, dict) and e.get('type') == 'xnu']
    if not xnu_entries:
        raise ValueError('payload has no XNU entry')
    seen_parts = set()
    for entry in xnu_entries:
        base_val = entry.get('args', '')
        if not isinstance(base_val, str):
            raise ValueError(f'XNU entry args has unsupported type {type(base_val).__name__}')
        tokens = base_val.split()
        for req in added:
            if req not in tokens:
                raise ValueError(f'repacked XNU entry missing required arg {req!r}')
        for rem in removed:
            if any(t.split('=', 1)[0] == rem for t in tokens):
                raise ValueError(f'repacked XNU entry still contains removed arg {rem!r}')
        cargs_val = entry.get('confirm_args')
        if cargs_val is None:
            confirm_opts = []
        elif isinstance(cargs_val, str):
            confirm_opts = [cargs_val]
        elif isinstance(cargs_val, list):
            if not all(isinstance(item, str) for item in cargs_val):
                raise ValueError('XNU entry confirm_args list must contain only strings')
            confirm_opts = cargs_val
        else:
            raise ValueError(f'XNU entry confirm_args has unsupported type {type(cargs_val).__name__}')
        boot_paths = [base_val + ' ' + opt for opt in confirm_opts] if confirm_opts else [base_val]
        for path_args in boot_paths:
            path_parts = []
            for t in path_args.split():
                k, sep, v = t.partition('=')
                if k == 'ufs-part':
                    if not sep or v not in VALID_UFS_PARTS:
                        raise ValueError(f'XNU entry has invalid ufs-part={v!r}')
                    path_parts.append(v)
            if len(set(path_parts)) > 1:
                raise ValueError(f'XNU entry has conflicting ufs-part values: {path_parts}')
            seen_parts.add(path_parts[0] if path_parts else None)
    if len(seen_parts) > 1:
        raise ValueError(f'XNU entries disagree on ufs-part: {sorted(str(p) for p in seen_parts)}')
    return next(iter(seen_parts))


def change_arguments(text, added, removed):
    names = {value.split('=', 1)[0] for value in added} | set(removed)
    blocks = re.split(r'(?m)(?=^\[\[entry\]\][ \t]*(?:#[^\n]*)?$)', text)
    changed = 0
    for index, block in enumerate(blocks):
        if not block.startswith('[[entry]]'):
            continue
        entry = tomllib.loads(block)['entry'][0]
        if entry.get('type') != 'xnu':
            continue
        raw_args = entry.get('args', '')
        if not isinstance(raw_args, str):
            raise ValueError('XNU entry args must be a string')
        values = [value for value in raw_args.split() if value.split('=', 1)[0] not in names]
        values += added
        line = ' '.join(values)
        if len(line.encode()) >= 1000:
            raise ValueError(f'XNU arguments use {len(line.encode())} bytes; the maximum is 999')
        block, count = re.subn(r'(?m)^args[ \t]*=[ \t]*"(?:\\.|[^"\\])*"[ \t]*(?:#[^\n]*)?$',
                               lambda _: 'args = ' + json.dumps(line), block)
        if count != 1:
            raise ValueError('require one quoted args value per XNU entry')
        blocks[index] = block
        changed += 1
    if not changed:
        raise ValueError('payload has no XNU entry')
    updated = ''.join(blocks)
    verify_xnu_toml(updated, added=added, removed=removed)
    return updated


UNXNFAT_HEADER = struct.Struct('<8sQII')
UNXNFAT_ENTRY = struct.Struct('<II')


def parse_unxnfat1_bounds(blob, start):
    """Validate a UNXNFAT1 packed payload starting at blob[start:] and return its exact unpadded length, or None."""
    rem = len(blob) - start
    if rem < UNXNFAT_HEADER.size:
        return None
    magic, raw_size, chunk_size, count = UNXNFAT_HEADER.unpack_from(blob, start)
    if magic != b'UNXNFAT1':
        return None
    if raw_size == 0 or (raw_size % 512) != 0 or raw_size > (1024 ** 3):
        return None
    # Match locked BootShim & UniXNU ramdisk codec: fixed 1 MiB chunks, max 1024 chunks, >= 8-byte compressed chunks.
    if chunk_size != MIB or count == 0 or count > 1024:
        return None
    if count != (raw_size + chunk_size - 1) // chunk_size:
        return None
    table_end = UNXNFAT_HEADER.size + count * UNXNFAT_ENTRY.size
    if table_end > rem:
        return None
    last_off, last_clen = UNXNFAT_ENTRY.unpack_from(
        blob, start + UNXNFAT_HEADER.size + (count - 1) * UNXNFAT_ENTRY.size)
    if last_off < table_end or last_clen < 8 or last_off + last_clen > rem:
        return None
    last_end = last_off + last_clen
    for i in range(count):
        off, clen = UNXNFAT_ENTRY.unpack_from(blob, start + UNXNFAT_HEADER.size + i * UNXNFAT_ENTRY.size)
        if off < table_end or clen < 8 or off + clen > last_end:
            return None
    return last_end


def split_v4_kernel(kernel_blob):
    """Decompress if gzipped and return (gzipped, combined, trailing_dtb)."""
    if kernel_blob[:2] == b'\x1f\x8b':
        decomp = zlib.decompressobj(16 + zlib.MAX_WBITS)
        combined = decomp.decompress(kernel_blob) + decomp.flush()
        if not decomp.eof:
            raise ValueError('v4 embedded kernel gzip stream is truncated')
        return True, combined, decomp.unused_data
    if len(kernel_blob) >= 64 and kernel_blob[56:60] == b'ARM\x64':
        img_size = struct.unpack_from('<Q', kernel_blob, 0x10)[0]
        if 64 <= img_size <= len(kernel_blob):
            return False, kernel_blob[:img_size], kernel_blob[img_size:]
    return False, kernel_blob, b''


def check_standalone_v4_kernel_safe(kernel_blob):
    """Fail-closed check for v4 images with standalone ramdisk: reject corrupt/truncated gzip or any
    BootShim-selectable UNXNFAT1 header at offset 0x300150 (including non-canonical chunk orderings)."""
    if kernel_blob[:2] == b'\x1f\x8b':
        try:
            decomp = zlib.decompressobj(16 + zlib.MAX_WBITS)
            raw = decomp.decompress(kernel_blob) + decomp.flush()
        except zlib.error as exc:
            raise ValueError(f'v4 kernel gzip decompression failed: {exc}') from exc
        if not decomp.eof:
            raise ValueError('v4 kernel gzip stream is truncated')
    else:
        # Inspect the full uncompressed kernel without trusting or slicing by declared ARM64 image_size.
        raw = kernel_blob
    if len(raw) >= BOOTSHIM_PAYLOAD_OFFSET + 8 and raw[BOOTSHIM_PAYLOAD_OFFSET:BOOTSHIM_PAYLOAD_OFFSET + 8] == b'UNXNFAT1':
        raise ValueError('refusing hybrid v4 boot image with both standalone ramdisk and embedded BootShim UNXNFAT1 payload')


def unpack_v4_embedded(kernel_blob):
    """Split a v4 kernel blob into (gzipped, base_combined, embedded_ramdisk, trailing_dtb)."""
    gzipped, combined, dtb = split_v4_kernel(kernel_blob)
    if len(combined) < 64 or combined[56:60] != b'ARM\x64':
        raise ValueError('v4 embedded kernel is missing required ARM64 Image header magic')
    arm64_img_size = struct.unpack_from('<Q', combined, 0x10)[0]
    if arm64_img_size != len(combined):
        raise ValueError(f'v4 embedded kernel ARM64 image_size ({arm64_img_size}) != combined size ({len(combined)})')
    # Collect ALL structurally valid UNXNFAT1 payloads (regardless of trailing length) so a dual-payload
    # image cannot hide a first payload that BootShim would load while rewriting a second trailing one.
    valid_payloads = []
    pos = 1
    while True:
        idx = combined.find(b'UNXNFAT1', pos)
        if idx < 0:
            break
        plen = parse_unxnfat1_bounds(combined, idx)
        if plen is not None:
            valid_payloads.append((idx, plen))
        pos = idx + 1
    if len(valid_payloads) != 1:
        raise ValueError(f'v4 boot image with empty ramdisk must contain one valid embedded UNXNFAT1 payload (found {len(valid_payloads)})')
    idx, plen = valid_payloads[0]
    if idx != BOOTSHIM_PAYLOAD_OFFSET:
        raise ValueError(f'v4 embedded UNXNFAT1 payload at unexpected offset {idx:#x} (expected BootShim payload offset {BOOTSHIM_PAYLOAD_OFFSET:#x})')
    expected_img_size = BOOTSHIM_PAYLOAD_OFFSET + ((plen + V4_PAGE - 1) // V4_PAGE * V4_PAGE)
    if arm64_img_size != expected_img_size:
        raise ValueError(f'v4 embedded kernel ARM64 image_size ({arm64_img_size:#x}) != expected padded payload end ({expected_img_size:#x})')
    tail = combined[idx + plen:]
    if any(tail):
        raise ValueError(f'v4 embedded UNXNFAT1 payload has non-zero trailing padding ({len(tail)} bytes)')
    return gzipped, combined[:idx], combined[idx:idx + plen], dtb


def pack_v4_embedded(gzipped, base_combined, ramdisk_bytes, dtb):
    """Re-embed a UNXNFAT1 packed ramdisk into the v4 kernel blob, updating ARM64 image_size."""
    if ramdisk_bytes[:8] != b'UNXNFAT1':
        raise ValueError('v4 embedded ramdisk requires a UNXNFAT1 packed payload')
    if len(base_combined) != BOOTSHIM_PAYLOAD_OFFSET or base_combined[56:60] != b'ARM\x64':
        raise ValueError('v4 embedded kernel base must be a 0x300150-byte ARM64 BootShim+FD image')
    pad = (-len(ramdisk_bytes)) & 0xfff
    padded = ramdisk_bytes + (b'\x00' * pad)
    combined_buf = bytearray(base_combined + padded)
    struct.pack_into('<Q', combined_buf, 0x10, len(combined_buf))
    combined = bytes(combined_buf)
    return (gzip.compress(combined, mtime=0) if gzipped else combined) + dtb


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--kernel-arg', action='append', default=[])
    parser.add_argument('--remove-arg', action='append', default=[])
    parser.add_argument('--partition-bytes', type=int)
    parser.add_argument('--payload-mib', type=int, help='FAT payload size for a diagnostic RAM boot')
    parser.add_argument('--payload-file', action='append', default=[], metavar='SOURCE=FAT_PATH')
    parser.add_argument('--kernel-tree', type=Path, help='Apply the payload entry/panic probes and POST seal from this resolved build tree to the replacement kernel')
    parser.add_argument('--uefi', type=Path, help='UEFI checkout providing the panic font')
    parser.add_argument('--core', type=Path, help='resolved UniXNU tree providing the payload codec')
    parser.add_argument('--write-effective-part', type=Path, help='Write final verified ufs-part (or empty) to this file')
    args = parser.parse_args()
    board = tomllib.loads((Path(__file__).resolve().parents[1] / 'board.toml').read_text())
    core = (args.core or Path(__file__).resolve().parents[1] / board['package']['unixnu']).resolve()
    sys.path.insert(0, str(core / 'scripts'))
    from unixnu import ramdisk as codec
    if args.output.exists() or args.input.resolve() == args.output.resolve():
        parser.error('choose a new output file')
    if args.write_effective_part is not None:
        wep_res = args.write_effective_part.resolve()
        if wep_res in (args.input.resolve(), args.output.resolve()) or args.write_effective_part.exists():
            parser.error('choose a new, non-colliding --write-effective-part file')
    blob = args.input.read_bytes()
    if len(blob) < 4096 or blob[:8] != b'ANDROID!':
        parser.error('require an Android boot image')

    hdr_ver = struct.unpack_from('<I', blob, 40)[0]
    embedded_v4 = False
    v4_meta = None
    second = b''
    sig_blob = b''

    if hdr_ver == 4:
        kernel_size, ramdisk_size, _os_ver, header_size = struct.unpack_from('<4I', blob, 8)
        signature_size = struct.unpack_from('<I', blob, V4_HEADER_SIZE - 4)[0]
        page = V4_PAGE
        if header_size != V4_HEADER_SIZE or kernel_size == 0:
            parser.error(f'invalid v4 boot header (header_size={header_size}, kernel_size={kernel_size})')
        align = lambda size: (size + page - 1) // page * page
        kernel_end = page + align(kernel_size)
        ramdisk_at = kernel_end
        sig_at = ramdisk_at + align(ramdisk_size)
        end = sig_at + align(signature_size)
        if end > len(blob) or any(blob[end:]):
            parser.error('v4 boot image has truncated sections or unknown trailing data')
        sig_blob = blob[sig_at:sig_at + signature_size]
        if signature_size > 0 and any(sig_blob):
            parser.error(f'refusing to repack signed v4 boot image (signature_size={signature_size}) without re-signing')
        kernel = blob[page:page + kernel_size]
        if ramdisk_size == 0:
            try:
                gzipped, base_combined, raw_ramdisk, dtb = unpack_v4_embedded(kernel)
            except ValueError as exc:
                parser.error(str(exc))
            embedded_v4 = True
            v4_meta = (gzipped, base_combined, dtb)
        else:
            try:
                check_standalone_v4_kernel_safe(kernel)
            except ValueError as exc:
                parser.error(str(exc))
            raw_ramdisk = blob[ramdisk_at:ramdisk_at + ramdisk_size]
    elif hdr_ver == 0:
        kernel_size, _, ramdisk_size, _, second_size, _, _, page, version, _ = struct.unpack_from('<10I', blob, 8)
        if version != 0 or page < 2048 or page & (page - 1) or kernel_size == 0:
            parser.error('require a valid sheng header-v0 image with power-of-two page size')
        align = lambda size: (size + page - 1) // page * page
        ramdisk_at = page + align(kernel_size)
        second_at = ramdisk_at + align(ramdisk_size)
        end = second_at + align(second_size)
        if end > len(blob) or any(blob[end:]):
            parser.error('boot image has truncated sections or unknown trailing data')
        kernel = blob[page:page + kernel_size]
        raw_ramdisk = blob[ramdisk_at:ramdisk_at + ramdisk_size]
        second = blob[second_at:second_at + second_size]
    else:
        parser.error(f'require a sheng header-v0 or header-v4 boot image (got v{hdr_ver})')

    payload_bytes = args.payload_mib * MIB if args.payload_mib is not None else None
    maximum = board['bootimg']['image']['ramdisk_max_bytes']
    if payload_bytes is not None and payload_bytes < MIB:
        parser.error('payload size must be at least 1 MiB')
    if args.partition_bytes and not embedded_v4:
        room = args.partition_bytes - page - align(len(kernel)) - align(len(second)) - align(len(sig_blob))
        if room < MIB:
            parser.error('boot partition leaves no room for the payload')
        maximum = min(maximum, room)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    effective_part = None
    with tempfile.TemporaryDirectory(prefix='sheng-repack-', dir=args.output.parent) as directory:
        work = Path(directory)
        original = work / 'original.img'
        original.write_bytes(raw_ramdisk)
        compressed = codec.packed(original)
        if compressed:
            decoded = work / 'decoded.img'
            codec.decode(original, decoded, core)
            original = decoded
        original_size = original.stat().st_size
        payload_bytes = payload_bytes or original_size
        if args.partition_bytes and not compressed:
            payload_bytes = min(payload_bytes, maximum // MIB * MIB)
        config = work / 'unixnu.toml'
        run('mcopy', '-i', original, '::/EFI/UniXNU/unixnu.toml', config)
        config.write_text(change_arguments(config.read_text(), args.kernel_arg, args.remove_arg))
        replacements = []
        for specification in args.payload_file:
            source, separator, destination = specification.partition('=')
            relative = Path(destination)
            if not separator or not Path(source).is_file() or relative.is_absolute() or '..' in relative.parts:
                parser.error('--payload-file needs an existing source and relative FAT path')
            if relative.as_posix().lower() == 'efi/unixnu/unixnu.toml':
                parser.error('--payload-file must not overwrite EFI/UniXNU/unixnu.toml')
            replacements.append((Path(source), relative))
        if args.kernel_tree:
            tree = args.kernel_tree.resolve()
            destination = Path('EFI/UniXNU/Payloads/kernel.macho')
            selected = [source for source, relative in replacements if relative == destination]
            if len(selected) != 1 or not any(relative == destination.with_suffix('.macho.vroot') for _, relative in replacements):
                parser.error('--kernel-tree requires one kernel.macho and its matching kernel.macho.vroot replacement')
            from unixnu.runtime import seed_uuid
            kernel_bytes = selected[0].read_bytes()
            initrds = {entry.get('initrd') for entry in tomllib.loads(config.read_text())['entry']
                       if entry.get('type') == 'xnu' and entry.get('initrd')}
            for index, initrd in enumerate(sorted(initrds)):
                seed = work / f'data-{index}.dbr'
                path = Path(initrd.replace('\\', '/'))
                path = Path(str(path).lstrip('/')) if path.is_absolute() else Path('EFI/UniXNU') / path
                run('mcopy', '-i', original, '::/' + path.as_posix(), seed)
                identity = seed_uuid(tree, seed)
                if identity.encode() + b'\0' not in kernel_bytes:
                    parser.error(f'replacement kernel does not contain payload Data UUID {identity}; rebuild with --data-ramdisk SEED')
            candidate = work / 'kernel.macho'
            candidate.write_bytes(kernel_bytes)
            env = dict(os.environ)
            if args.uefi:
                env['UNIXNU_UEFI'] = str(args.uefi.resolve())
            if board.get('payload', {}).get('panic_screen'):
                subprocess.run([sys.executable, str(tree / 'scripts/patch-xnu-entry-probe.py'),
                                str(candidate), '--panic-screen', '--no-reset'], cwd=tree, env=env, check=True)
                if b'_source_corecrypto14_bootstrap\0' in candidate.read_bytes():
                    subtype = struct.unpack_from('<I', candidate.read_bytes(), 8)[0] & 0xff
                    env['UNIXNU_XNU_ARCH'] = {0: 'arm64', 2: 'arm64e'}[subtype]
                    line = ' '.join(entry.get('args', '') for entry in tomllib.loads(config.read_text())['entry']
                                    if entry.get('type') == 'xnu')
                    subprocess.run([sys.executable, str(tree / 'scripts/seal-source-crypto-kernel.py'),
                                    str(candidate), '--kernel-args', line], cwd=tree, env=env, check=True)
            replacements = [(candidate if relative == destination else source, relative) for source, relative in replacements]
        payload = original
        # Rebuild file replacements on a fresh FAT with zeroed free clusters.
        if payload_bytes != original_size or replacements:
            files = work / 'files'
            files.mkdir()
            run('mcopy', '-s', '-i', original, '::*', files)
            (files / 'EFI/UniXNU/unixnu.toml').write_bytes(config.read_bytes())
            for source, relative in replacements:
                destination = files / relative
                destination.parent.mkdir(parents=True, exist_ok=True)
                destination.write_bytes(source.read_bytes())
            payload = work / 'resized.img'
            with payload.open('wb') as output:
                output.truncate(payload_bytes)
            run('mformat', '-i', payload, '-T', payload_bytes // 512, '-h', 64, '-s', 32, '-v', 'SHENGESP', '::')
            for path in sorted(files.iterdir()):
                run('mcopy', '-s', '-i', payload, path, '::/')
        else:
            for source, relative in replacements:
                run('mcopy', '-o', '-i', payload, source, '::/' + relative.as_posix())
            run('mcopy', '-o', '-i', payload, config, '::/EFI/UniXNU/unixnu.toml')

        # Read back EFI/UniXNU/unixnu.toml from the final FAT payload and verify args & ufs-part consistency.
        verify_toml = work / 'verify-unixnu.toml'
        run('mcopy', '-i', payload, '::/EFI/UniXNU/unixnu.toml', verify_toml)
        effective_part = verify_xnu_toml(verify_toml.read_text(), added=args.kernel_arg, removed=args.remove_arg)

        if compressed:
            packed = work / 'packed.img'
            codec.encode(payload, packed, core)
            ramdisk = packed.read_bytes()
        else:
            ramdisk = payload.read_bytes()
        if len(ramdisk) > maximum:
            parser.error(f'encoded ramdisk exceeds the {maximum}-byte sheng limit; use matching compressed-payload firmware')

    header = bytearray(blob[:page])
    if hdr_ver == 4:
        if embedded_v4:
            gzipped, base_combined, dtb = v4_meta
            new_kernel = pack_v4_embedded(gzipped, base_combined, ramdisk, dtb)
            new_ramdisk = b''
            struct.pack_into('<I', header, 8, len(new_kernel))
            struct.pack_into('<I', header, 12, 0)
        else:
            new_kernel = kernel
            new_ramdisk = ramdisk
            struct.pack_into('<I', header, 12, len(new_ramdisk))
        sections = (new_kernel, new_ramdisk, sig_blob)
        if args.partition_bytes:
            total_out = page + sum(align(len(s)) for s in sections)
            if total_out > args.partition_bytes:
                parser.error(f'repacked v4 boot image ({total_out} bytes) exceeds partition size ({args.partition_bytes} bytes)')
    else:
        struct.pack_into('<I', header, 16, len(ramdisk))
        digest = hashlib.sha1()
        for section in (kernel, ramdisk, second):
            digest.update(section)
            digest.update(struct.pack('<I', len(section)))
        header[576:608] = digest.digest() + bytes(12)
        sections = (kernel, ramdisk, second)

    with args.output.open('wb') as output:
        output.write(header)
        for section in sections:
            output.write(section)
            output.write(bytes(align(len(section)) - len(section)))

    # Post-write verification: re-parse the written Android boot image, extract & decode its final ramdisk,
    # and re-verify EFI/UniXNU/unixnu.toml before emitting --write-effective-part.
    final_blob = args.output.read_bytes()
    if len(final_blob) < page or final_blob[:8] != b'ANDROID!':
        parser.error('post-write verification failed: output is not a valid Android boot image')
    if hdr_ver == 4:
        fk_sz, fr_sz, _, fhdr_sz = struct.unpack_from('<4I', final_blob, 8)
        if fhdr_sz != V4_HEADER_SIZE or fk_sz == 0:
            parser.error('post-write verification failed: invalid v4 header')
        final_kernel = final_blob[page:page + fk_sz]
        if fr_sz == 0:
            if not embedded_v4:
                parser.error('post-write verification failed: unexpected empty standalone ramdisk')
            _, _, final_raw_rd, _ = unpack_v4_embedded(final_kernel)
        else:
            if embedded_v4:
                parser.error('post-write verification failed: expected empty standalone ramdisk for embedded v4')
            try:
                check_standalone_v4_kernel_safe(final_kernel)
            except ValueError as exc:
                parser.error(f'post-write verification failed: {exc}')
            fr_at = page + align(fk_sz)
            final_raw_rd = final_blob[fr_at:fr_at + fr_sz]
    else:
        fk_sz, _, fr_sz = struct.unpack_from('<3I', final_blob, 8)
        fr_at = page + align(fk_sz)
        final_raw_rd = final_blob[fr_at:fr_at + fr_sz]
    with tempfile.TemporaryDirectory(prefix='sheng-repack-verify-') as vdir:
        vwork = Path(vdir)
        v_raw = vwork / 'final-raw.img'
        v_raw.write_bytes(final_raw_rd)
        if compressed:
            if not codec.packed(v_raw):
                parser.error('post-write verification failed: encoded ramdisk is not a valid UNXNFAT1 image')
            v_fat = vwork / 'final-fat.img'
            codec.decode(v_raw, v_fat, core)
        else:
            v_fat = v_raw
        v_toml = vwork / 'final-unixnu.toml'
        run('mcopy', '-i', v_fat, '::/EFI/UniXNU/unixnu.toml', v_toml)
        final_part = verify_xnu_toml(v_toml.read_text(), added=args.kernel_arg, removed=args.remove_arg)
        if final_part != effective_part:
            parser.error(f'post-write verification failed: effective ufs-part changed ({effective_part!r} -> {final_part!r})')

    if args.write_effective_part:
        fd = os.open(str(args.write_effective_part), os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as f:
                f.write((final_part or '') + '\n')
        except BaseException:
            try:
                os.close(fd)
            except OSError:
                pass
            raise
    print(f'{args.output}: {args.output.stat().st_size} bytes, FAT {payload_bytes // MIB} MiB, encoded ramdisk {len(ramdisk)} bytes')


if __name__ == '__main__':
    main()
