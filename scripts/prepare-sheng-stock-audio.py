#!/usr/bin/env python3
"""Generate local stock audio data for the existing board builder. No downloads.

The manifest is an explicitly selected local development input, not a statement
that the supplied calibration or graph has been qualified on the device.
"""
import argparse
import json
from pathlib import Path
import re
from sheng_stock_audio import backend, make_plan, parse_dax_speaker_profile, parse_dax_speaker_tuning, require, sha
from sheng_cs35_firmware import firmware, coefficients

KEYS = {0xa1000000: 0xa1000001, 0xa2000000: 0xa2000001, 0xab000000: 1, 0xac000000: 0xac000002}
AMPS = ('TRL', 'TLH', 'TLL', 'BLH', 'BLL', 'BRL')


def runtime_controls(fw):
    for algorithm, name, writable in ((0x1820d6, 'HALO_STATE', True),
                                      (0x5f212, 'AUDIO_STATE', False),
                                      (0x5f212, 'ERROR', False),
                                      (0x5f224, 'ALLOW_ACT_BOOT', True),
                                      (0x5f210, 'CAL_AMBIENT', True),
                                      (0x5f20e, 'INP_CND_CH_BAL', True)):
        matches = [c for c in fw['controls'] if c['name'] == name and c['algorithm'] == algorithm]
        require(len(matches) == 1, 'required runtime control: ' + name)
        c = matches[0]
        require(c['kind'] == 5 and c['bytes'] == 4 and c['flags'] & 1 and
                (not writable or c['flags'] & 2), 'runtime control type/access: ' + name)


def generate(manifest, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    preamble = '/* Generated local stock inputs. Build output only. */\n#include "ShengStockAudio.h"\n'
    if manifest is None:
        (output / 'ShengStockAudioData.c').write_text(preamble + 'const ShengStockAudio native_stock_audio = {0};\n')
        result = dict(available=False, reason='no local stock input manifest', inputs=[])
        (output / 'stock-audio.json').write_text(json.dumps(result, indent=2) + '\n')
        return result
    manifest = Path(manifest).resolve()
    raw = manifest.read_bytes()
    require(len(raw) <= 65536, 'manifest too large')
    doc = json.loads(raw)
    require(doc.get('schema') == 1 and doc.get('device') == 'sheng', 'stock manifest schema/device')
    required = {'acdb', 'resource', 'mixer', 'firmware'} | set(AMPS)
    input_keys = set(doc.get('inputs', {}))
    require(required <= input_keys and input_keys <= (required | {'dax'}), 'exact stock input set required')
    inputs, evidence = {}, []
    for name in sorted(input_keys):
        item = doc['inputs'][name]
        require(set(item) == {'path', 'sha256'}, 'manifest input fields')
        require(isinstance(item['sha256'], str) and re.fullmatch('[0-9a-f]{64}', item['sha256']), 'SHA256 required')
        path = Path(item['path'])
        path = (manifest.parent / path).resolve() if not path.is_absolute() else path.resolve()
        require(path.is_file() and 0 < path.stat().st_size <= 16 * 1024 * 1024, 'input missing/size: ' + name)
        data = path.read_bytes()
        require(sha(data) == item['sha256'], 'input SHA256 mismatch: ' + name)
        inputs[name] = data
        evidence.append(dict(name=name, path=str(path), bytes=len(data), sha256=sha(data)))
    dax_tuning = None
    dax_profile = None
    dax_clarity = None
    # dax_alternates: speaker tunings to build in beside the active one, for switching at run time. "+stock-bass" keeps the active bass.
    alternates = []
    for entry in doc.get('dax_alternates') or []:
        require('dax' in inputs and len(alternates) < 7, 'dax_alternates needs the dax input and at most 7 entries')
        match = re.fullmatch(r'([A-Za-z0-9_]{1,64})(\+stock-bass)?', entry) if isinstance(entry, str) else None
        require(match is not None, 'invalid dax_alternates entry')
        alternates.append((parse_dax_speaker_tuning(inputs['dax'], match.group(1)), match.group(2) is not None))
    if 'dax' in inputs and ('dax_tuning' in doc or not alternates):
        tuning_name = doc.get('dax_tuning', 'speaker_landscape')
        require(isinstance(tuning_name, str) and re.fullmatch('[A-Za-z0-9_]{1,64}', tuning_name),
                'invalid dax_tuning name')
        dax_tuning = parse_dax_speaker_tuning(inputs['dax'], tuning_name)
        if 'dax_profile' in doc and doc['dax_profile'] is not None:
            profile_name = doc['dax_profile']
            require(isinstance(profile_name, str) and re.fullmatch('[A-Za-z0-9_]{1,64}', profile_name),
                    'invalid dax_profile name')
            dax_profile = parse_dax_speaker_profile(inputs['dax'], profile_name)
        if 'dax_clarity' in doc and doc['dax_clarity'] is not None:
            clarity_name = doc['dax_clarity']
            require(isinstance(clarity_name, str) and re.fullmatch('[A-Za-z0-9_-]{1,64}', clarity_name),
                    'invalid dax_clarity name')
            dax_clarity = clarity_name
    plan = make_plan(inputs['acdb'], KEYS, dax_tuning=dax_tuning, dax_profile=dax_profile, dax_clarity=dax_clarity,
                     dax_alternates=alternates)
    for iid, mid in ((0x4001, 0x07001000), (0x4003, 0x07001005), (0x4004, 0x07001003)):
        require(plan['modules'].get(iid, {}).get('mid') == mid, 'unsupported stock PCM boundary')
    transport = backend(inputs['resource'], inputs['mixer'])
    fw = firmware(inputs['firmware'])
    runtime_controls(fw)
    co = {name: coefficients(inputs[name], fw) for name in AMPS}
    require(len(plan['open']) <= 16384 and sum(map(len, plan['calibration'])) <= 16384, 'APM scratch capacity')
    lines, cache = [preamble], {}

    ro_const = '__attribute__((section("__DATA_CONST,__const"))) '

    def blob(data):
        digest = sha(data)
        if digest not in cache:
            symbol = 'stock_bytes_' + str(len(cache))
            cache[digest] = symbol
            lines.append('static const uint8_t ' + symbol + '[] ' + ro_const + '= {\n' +
                         '\n'.join(','.join(str(x) for x in data[i:i+32]) + ',' for i in range(0, len(data), 32)) + '\n};\n')
        return cache[digest]

    str_cache = {}

    def cstr(text):
        if text not in str_cache:
            symbol = 'stock_str_' + str(len(str_cache))
            str_cache[text] = symbol
            lines.append(f'static const char {symbol}[] {ro_const}= {json.dumps(text)};\n')
        return str_cache[text]

    graph, cal, enable = (blob(data) for data in (plan['open'], b''.join(plan['calibration']), plan['enable']))
    segments = [f'{{{s["register"]}u,{len(s["data"])}u,{blob(s["data"])}}}' for s in fw['segments']]
    lines.append(f'static const Cs35FirmwareSegment stock_firmware[] {ro_const}= {{' + ','.join(segments) + '};\n')
    for name in AMPS:
        records = [f'{{{c["kind"]}u,{c["offset"]}u,{c["algorithm"]}u,{c["version"]}u,{len(c["data"])}u,{blob(c["data"])}}}'
                   for c in co[name]]
        lines.append(f'static const Cs35Coefficient stock_{name}[] {ro_const}= {{' + ','.join(records) + '};\n')
    records = ['{%du,%du,%du,%du,%s}' % (c['algorithm'], c['kind'], c['words'], c['bytes'], cstr(c['name']))
               for c in fw['controls']]
    lines.append(f'static const Cs35Control stock_controls[] {ro_const}= {{' + ','.join(records) + '};\n')
    lines.append(f'static const uint32_t stock_subgraphs[] {ro_const}= {{' + ','.join(str(s) + 'u' for s in plan['order']) + '};\n')
    amps = [f'{{stock_{a["name"]},{len(co[a["name"]])}u,{a["rx1"]}u,{a["rx2"]}u,{a["gain"]}u,' +
            '{' + ','.join(str(v)+'u' for v in a['tx_sources']) + '},{' +
            ','.join(str(v)+'u' for v in a['tx_slots']) + '},' +
            f'{a["tx_mask"]}u,{a["noise_gate"]}u,{a["dre"]}u}}' for a in transport['amps']]
    if plan['tunings']:
        sets = [f'{{{blob(data)},{len(data)}u}}' for _, data in plan['tunings']]
        lines.append(f'static const ArStockBytes stock_tunings[] {ro_const}= {{' + ','.join(sets) + '};\n')
    lines.append(f'const ShengStockAudio native_stock_audio {ro_const}= {{1, ' +
                 f'{{{graph},{len(plan["open"])}u}},{{{cal},{sum(map(len, plan["calibration"]))}u}},{{{enable},{len(plan["enable"])}u}},' +
                 f'stock_subgraphs,{len(plan["order"])}u,{plan["dap_iid"]}u,0x4001u,0x4003u,0x4004u,' +
                 f'stock_firmware,{len(segments)}u,stock_controls,{len(records)}u,' + '{' + ','.join(amps) + '}' +
                 (f',stock_tunings,{len(plan["tunings"])}u' if plan['tunings'] else ',0,0u') + '};\n')
    generated = ''.join(lines)
    (output / 'ShengStockAudioData.c').write_text(generated)
    result = dict(available=True, activation='selected at boot; output requires DAP readback, graph negotiation, owned PCM progress and six healthy amps',
                  manifest_sha256=sha(raw), inputs=evidence, subgraphs=plan['order'],
                  modules=len(plan['modules']), dap_iid=plan['dap_iid'], dap_overrides=plan['dap_overrides'],
                  dax_tuning=plan['dax_tuning'], dax_profile=plan['dax_profile'],
                  dax_clarity=plan['dax_clarity'], dax_overrides=plan['dax_overrides'],
                  dap_tunings=[dict(name=name, bytes=len(data), sha256=sha(data)) for name, data in plan['tunings']],
                  graph_bytes=len(plan['open']),
                  calibration_blocks=len(plan['calibration']), calibration_bytes=sum(map(len, plan['calibration'])),
                  deferred_connections=[dict(connection=list(link), external_owner=plan['owners'][link[2] if link[0] in plan['modules'] else link[0]])
                                        for link in plan['deferred_connections']],
                  backend=transport, tdm=plan['tdm'], boundaries=plan['boundaries'],
                  amp_delta_policy='base Protection coefficients; no Delta Select request in selected mixer route',
                  firmware_segments=len(segments), controls=len(records),
                  coefficients={name: len(co[name]) for name in AMPS},
                  generated_sha256=sha(generated.encode()))
    (output / 'stock-audio.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = generate(args.manifest, args.out)
    except (ValueError, OSError, KeyError, TypeError) as e:
        raise SystemExit('stock audio: ' + str(e))
    print(json.dumps(dict(available=result['available'], report=str(args.out / 'stock-audio.json'))))
