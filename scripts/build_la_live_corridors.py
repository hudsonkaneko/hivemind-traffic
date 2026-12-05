"""Live-scene corridors at two more merges of the LA model: the centre and a loop exit (not benchmark corridors).

The user asked how we know the live driver works on every area of the model (December 4, 2026) and then said "Yes,
both" to a Pasadena transfer test and to corridors through the loops and the centre. The benchmark has two corridors
(Adams and Pasadena on CA-110, scripts/build_la_10_110_corridors_exact.py). The environment drives one shape only: a
one-lane ramp ending on the right lane of a three-lane road (edges sb1-sb5 and mlk_on). Every merge of the lane graph
was listed (December 5); beside Adams and Pasadena, two more have that shape:

- `la-10-wb-centre-onramp`: I-10 westbound at (322, -141), the on-ramp way 148356727 joining from the street below;
  the road comes off the SE loop and descends from 11.6 m to 0.5 m through the merge (the centre's stacked decks).
- `la-10-eb-nw-loop-onramp`: I-10 eastbound at (-650, -51), right where the NW loop's lead road hands the loop's
  traffic to I-10; a 55 m street on-ramp (25448202, the model's shortest) joins it. The loop's trunk has five lanes,
  so the three-lane road starts at the lead road, 153 m before the merge (upstream_m 150).

The other merges are lane additions (a ramp that becomes a new lane: the loop leads, 1013054037, 124165214,
25448272), left-side joins, or one-lane connector merges, which the environment's corridor shape does not have.

Everything is cut exactly as the benchmark's exact builder cuts (its code, unchanged: this script adds its two sites
to that builder's site table at run time only). Output goes to outputs/live-loop/la-corridors-live-01/<id>/.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts import build_la_10_110_corridors_exact as exact  # noqa: E402

OUTPUT = ROOT / 'outputs/live-loop/la-corridors-live-01'
SITES = {
    'la-10-wb-centre-onramp': dict(
        direction='I-10 westbound', through_lanes=3, merge_way=607246653,
        upstream_ways=(124165215,), downstream_ways=(607246653, 1119801766),
        ramp_lanes=('148356727_0',), upstream_m=450., auxiliary_length_m=0.,
        note='centre: comes off the SE loop, descends through the stacked decks; live scene only'),
    'la-10-eb-nw-loop-onramp': dict(
        direction='I-10 eastbound', through_lanes=3, merge_way=866658576,
        upstream_ways=(9000000003, 51538573), downstream_ways=(866658576,),
        ramp_lanes=('25448202_0',), upstream_m=150., auxiliary_length_m=0.,
        note='NW loop exit: the three-lane road starts at the loop lead road; 55 m street on-ramp; live scene only'),
}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args(argv)
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / 'outputs') or output.exists():
        raise ValueError('Corridor output must be a fresh project outputs directory')
    for ident in SITES:
        if ident in exact.SITES:
            raise ValueError(f'{ident} is already a benchmark site')
    exact.SITES.update(SITES)                     # run time only; the builder's own table is not edited
    try:
        output.mkdir(parents=True)
        entries = [exact.build(output / ident, ident) for ident in SITES]
    finally:
        for ident in SITES:
            exact.SITES.pop(ident, None)
    print(json.dumps([dict(id=e['id'], sha256=e['network_sha256'], **{k: round(e['layout'][k], 1) for k in
                     ('corridor_length_m', 'upstream_m', 'downstream_m', 'ramp_length_m')},
                     passed=e['compiled_checks']['passed']) for e in entries], indent=1))


if __name__ == '__main__':
    main()
