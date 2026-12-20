#!/usr/bin/env python3
"""Replay recorded walking inputs only; no ROS, SDK, commands or robot connection.

This is a gate-decision comparison on fixed historical inputs. It does not
simulate how different outputs would change the real trajectory or obstacles.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from staged_navigation import StagedNavigation, MAX_FORWARD, MAX_TURN


def replay_fixture(fixture):
    report = dict(kind='fixed_input_gate_replay', samples=0, observed_realignments=0,
                  replayed_realignments=0, observed_zero_with_forward_command=0,
                  replayed_zero_with_forward_command=0)
    reasons = Counter()
    for segment in fixture['segments']:
        first = segment['samples'][0]
        nav = StagedNavigation(segment['target'], first['t'])
        nav.configure(fixture['paths'][first['route']], first['pose'], first['t'])
        # The fixture begins inside an already-active walking action. Initial
        # alignment/arrival are verified separately by the navigation tests.
        nav._begin('walk', first['pose'], first['t'])
        nav.take_dispatch()
        report['observed_realignments'] += segment['observed_next_phase'] == 'settle_align'
        for sample in segment['samples']:
            if nav.phase != 'walk':break
            nav.update_route(fixture['paths'][sample['route']], sample['t'])
            local = sample['local_path']
            values = nav.step(sample['pose'], sample['command'], sample['command_fresh'], sample['t'],
                              local_path=fixture['paths'][local] if local is not None else None)
            assert 0<=values[0]<=MAX_FORWARD and values[1]==0 and abs(values[2])<=MAX_TURN, values
            report['samples'] += 1
            reasons[nav.decision['reason']] += 1
            if sample['command_fresh'] and sample['command'][0] > .001:
                observed = sample.get('observed_gateway')
                if observed is not None and not any(abs(v) > .0001 for v in observed):
                    report['observed_zero_with_forward_command'] += 1
                if not any(abs(v) > .0001 for v in values):
                    report['replayed_zero_with_forward_command'] += 1
        report['replayed_realignments'] += nav.realign_count
    report['reasons'] = dict(reasons)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture', type=Path, default=ROOT/'tests/fixtures/walking_realign.json')
    args = parser.parse_args()
    print(json.dumps(replay_fixture(json.loads(args.fixture.read_text())), ensure_ascii=False, indent=2))


if __name__ == '__main__':main()
