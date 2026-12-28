#!/usr/bin/env python3
"""只读核验 SITL 悬停任务中断后，从心跳超时到接地上锁的日志。"""

import argparse
import json
from pathlib import Path
import re


def timestamps(log, fragment):
    return [float(t) for t in re.findall(
        r'\[([0-9]+\.[0-9]+)\][^\n]*?' + re.escape(fragment), log)]


def review(witness, supervisor, stack, px4, after):
    """Require independent observer, supervisor, simulator and final state evidence."""
    interrupted, = [e for e in witness if e['event'] == 'interrupt']
    end, = [e for e in witness if e['event'] == 'end']
    pulses = [e for e in witness if e['event'] == 'heartbeat']
    if not pulses or not pulses[-1]['phase'].startswith('RUN:1:'):
        raise ValueError('缺少悬停任务心跳')
    last = pulses[-1]['t']
    if last > interrupted['t'] or not interrupted['armed'] or interrupted['failsafe']:
        raise ValueError('心跳恢复或中断时仿真状态异常')
    if any(e['event'] == 'fallback' for e in witness):
        raise ValueError('曾启用备用降落')
    timeout, = re.findall(r'心跳 .*?超过 ([\d.]+) s 未更新', supervisor)
    commands = [e for e in witness if e['event'] == 'cmd' and e['t'] > interrupted['t']]
    sent = timestamps(supervisor, '监督层下发 land_fast：心跳已停')
    if (not sent or len(commands) != len(sent) or sent[0] - last < float(timeout)
            or any(c['value'] != 'land_fast' or abs(c['t'] - t) > 0.5
                   for c, t in zip(commands, sent))):
        raise ValueError('未能将超时、监督请求与实际指令配对')
    start, = timestamps(stack, '快速降落：起始高度')
    force, = timestamps(stack, '快速降落完成，强制上锁')
    contacts = [t for t in timestamps(stack, 'ground_contact') if start <= t <= force]
    disarm, = [e['t'] for e in witness if e['event'] == 'armed'
               and e['value'] is False and e['t'] > interrupted['t']]
    if (not contacts or abs(start - sent[0]) > 0.5
            or not interrupted['t'] < start < contacts[0] <= force <= disarm <= end['t']
            or sent[-1] > disarm):
        raise ValueError('下降、接地和上锁的先后关系不成立')
    if (not re.search(r'Takeoff detected.*Disarmed by external command', px4, re.S)
            or not re.search(r'armed=False .*failsafe=False', after)
            or end['armed'] or end['failsafe']):
        raise ValueError('最终 PX4 状态缺失或异常')
    return dict(last_heartbeat=last, timeout_s=float(timeout), requests=len(sent),
                request_s=round(sent[0] - last, 3), contact_s=round(contacts[0] - last, 3),
                disarmed_s=round(disarm - last, 3), contact_to_disarm_s=round(disarm - contacts[0], 3),
                fallback=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    folder = parser.parse_args().folder
    try:
        witness = [json.loads(line) for line in (folder / 'witness.jsonl').read_text().splitlines()]
        logs = [(folder / f'{name}.log').read_text() for name in ('supervisor', 'stack', 'px4', 'after')]
        print(json.dumps(review(witness, *logs), allow_nan=False))
    except (KeyError, ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
