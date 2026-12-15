#!/usr/bin/env python3
"""Recompute recorded monitoring decisions, including rejected arrivals."""
import argparse
import json
from uoa_core.runtime import Monitor
from uoa_core.legacy_runtime import Monitor as LegacyMonitor
from uoa_core.recording import json_restore
from uoa_core.identity import stable_hash

def legacy_identity_value(value):
    if isinstance(value, dict):
        return {k: legacy_identity_value(v) for k,v in value.items()}
    if isinstance(value, float):
        return format(value, ".17g")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('record')
    args = parser.parse_args()
    count = 0
    with open(args.record, encoding='utf-8') as stream:
        header = json.loads(next(stream))
        core = None
        footer = None
        for line in stream:
            row = json_restore(json.loads(line))
            if row.get("footer"):
                footer = row
                continue
            if footer is not None:
                raise SystemExit("Records after footer")
            if core is None:
                cls = Monitor if row["report"]["schema"] == "uoa.phase0.monitor.v3" else LegacyMonitor
                core = cls(header["parameters"])
            if row['report']['schema'] == 'uoa.phase0.monitor.v1':
                core.parameter_id = stable_hash(legacy_identity_value(header['parameters']))
            if row['report']['schema'] == 'uoa.phase0.monitor.v3':
                result = core.step(row['time'], row['arrivals'], row['clock_stalled'], row['system_events'])
            else:
                result = core.step(row['time'], row['arrivals'], row['clock_stalled'])
            if row['report']['schema'] == 'uoa.phase0.monitor.v1':
                result.pop('goal', None)
                result['schema'] = 'uoa.phase0.monitor.v1'
            if result != row['report']:
                raise SystemExit('Replay mismatch at decision %d' % (count+1))
            count += 1
        if header.get('schema') == 'uoa.phase0.record.v3':
            if footer is None or not footer.get('complete') or footer['records'] != count:
                raise SystemExit('Incomplete recording: missing/failed footer or record count')
    print('Verified %d decisions; no motion commands produced.' % count)


if __name__ == '__main__':
    main()
