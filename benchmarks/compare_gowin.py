"""Compare release binaries on the same Yosys netlist. See benchmarks/README.md."""

import argparse
import hashlib
import json
import os
import re
import subprocess
import tempfile
import time
from pathlib import Path


def run(cmd, env):
    start = time.monotonic()
    result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, env=env)
    elapsed = round(1000 * (time.monotonic() - start))
    if result.returncode:
        raise SystemExit(result.stdout)
    return elapsed, result.stdout


def compare(args, work):
    env = os.environ.copy()
    env.pop('SILOOM_LOOKAHEAD_CACHE', None)
    common = ['--json', args.json]
    if args.sdc:
        common += ['--sdc', args.sdc]
    pnr = work / 'pnr.json'
    flags = ['gowin', *common, '--db', args.db, '--part', args.part,
             '--cst', args.cst, '--archive', work / 'device.slmar',
             '--threads', str(args.threads), '--effort', 'fast', '--pnr-json', pnr]
    if args.gpio:
        flags += ['--i2c-as-gpio', '--sspi-as-gpio']
    if args.gpu:
        flags += ['--gpu']
    # Build the device archive outside the timed runs and pin the expected output.
    run([args.before, *flags], env)
    reference = hashlib.sha256(pnr.read_bytes()).hexdigest()
    cache = work / 'fields'
    cases = [('before', args.before, env),
             ('warm', args.after, {**env, 'SILOOM_LOOKAHEAD_CACHE': str(cache)})]
    fields = {}
    for i in range(args.repeat + 1):
        # Alternate order to distribute thermal drift between the two runs.
        order = cases if i % 2 else reversed(cases)
        for label, binary, variables in (order if i else cases[1:]):
            elapsed, log = run([binary, *flags], variables)
            digest = hashlib.sha256(pnr.read_bytes()).hexdigest()
            if digest != reference:
                raise SystemExit(f'{label}: output changed: {digest} != {reference}')
            if label == 'warm':
                entries = {p: p.stat().st_mtime_ns for p in cache.glob('v1-*/*')}
                if not entries or (i and entries != fields):
                    raise SystemExit('cache missing or rewritten on warm run: ' + log)
                fields = entries
            summary = next(line for line in log.splitlines() if 'siloom gowin OK:' in line)
            if 'device=archive-hit' not in summary:
                raise SystemExit('device archive miss: ' + summary)
            metrics = {k: int(v) for k, v in re.findall(
                r'(?: |\(|,)(cells|nets|pips|hpwl|wns|whs|fmax|place|route|iters|pops|pnr)=(-?\d+)',
                re.sub(r'clocks=\[.*?\]', '', summary))}
            print(json.dumps(dict(case=label if i else 'cold', run=i, wall_ms=elapsed,
                                  sha256=digest, **metrics)), flush=True)

    # Exercise mixed hits and misses on a real field, not a synthetic cache file.
    entry = next(iter(fields))
    original = entry.read_bytes()
    entry.write_bytes(bytes([original[0] ^ 1]) + original[1:])
    run([args.after, *flags], cases[1][2])
    if entry.read_bytes() != original or hashlib.sha256(pnr.read_bytes()).hexdigest() != reference:
        raise SystemExit('failed to recover a corrupt field without changing the route')

    if args.nextpnr:
        report = work / 'timing.json'
        cmd = [args.nextpnr, *common, '--device', args.part, '--threads', str(args.threads),
               '--vopt', 'family=' + args.db.name.removesuffix('.msgpack.xz'),
               '--vopt', f'cst={args.cst}', '--report', report, '--write', pnr,
               '--timing-allow-fail']
        if args.chipdb:
            cmd += ['--chipdb', args.chipdb]
        if args.gpio:
            cmd += ['--vopt', 'i2c_as_gpio', '--vopt', 'sspi_as_gpio']
        elapsed, _ = run(cmd, env)
        try:
            clocks = json.loads(report.read_text())['fmax']
        except (OSError, ValueError, KeyError) as error:
            raise SystemExit(f'bad nextpnr report: {error}') from error
        print(json.dumps({'case': 'nextpnr', 'wall_ms': elapsed, 'clocks': clocks}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ['before', 'after', 'json', 'db', 'part', 'cst']:
        parser.add_argument('--' + name, required=True, type=Path if name == 'db' else str)
    for name in ['sdc', 'nextpnr', 'chipdb']:
        parser.add_argument('--' + name)
    parser.add_argument('--gpio', action='store_true', help='release SSPI and I2C pins')
    parser.add_argument('--gpu', action='store_true')
    parser.add_argument('--threads', type=int, default=16)
    parser.add_argument('--repeat', type=int, default=3)
    with tempfile.TemporaryDirectory() as directory:
        compare(parser.parse_args(), Path(directory))
