"""Copy of la-sandbox-net-02 with the I-10 EB connectors after n62 widened (a TEST copy; the original is untouched).

OSM tags w121941958, w148356752 and the sim-only lead-in w9000000008 as 1 lane. Usage:
    python scripts/make_lane_fix_net.py --lanes 3        # writes outputs/live-loop/la-sandbox-net-02-lanes3
The copy has the same nodes, shapes and every other connection as net-02. Widened edges get numLanes=K, their
through connections are one-to-one by lane (the feeding w519308884 lane and w1528870870 still enter on the right-hand
lane; SUMO's lane changing spreads cars over the new lanes), w9000000008 lanes 0..K-1 feed w9000000007 lanes 0..K-1.
"""
import argparse, json, shutil, subprocess, sys, xml.etree.ElementTree as ET
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from traffic import la_sandbox as S

WIDEN = ('w121941958', 'w148356752', 'w9000000008')

def make(lanes):
    src = S.sandbox_network(ROOT)
    dst = ROOT / f'{S.SANDBOX_DIR}-lanes{lanes}'
    dst.mkdir(parents=True, exist_ok=True)
    for n in ('nodes.nod.xml', 'edges.edg.xml', 'connections.con.xml'):
        shutil.copy(src / n, dst / n)
    et = ET.parse(dst / 'edges.edg.xml')
    for e in et.getroot().iter('edge'):
        if e.get('id') in WIDEN:
            e.set('numLanes', str(lanes))
    et.write(dst / 'edges.edg.xml', encoding='utf-8', xml_declaration=True)
    ct = ET.parse(dst / 'connections.con.xml'); root = ct.getroot()
    new = []
    for c in list(root.iter('connection')):
        pair = (c.get('from'), c.get('to'))
        if pair in (('w121941958', 'w148356752'), ('w148356752', 'w9000000008'), ('w9000000008', 'w9000000007')):
            root.remove(c)
            for k in range(lanes):
                new.append(dict(c.attrib, fromLane=str(k), toLane=str(k)))
    for a in new:
        ET.SubElement(root, 'connection', a)
    # the 2-lane feeder's left lane keeps going to the rightmost... leftmost widened lane: feeder lane 1 -> lane 0 as before
    ct.write(dst / 'connections.con.xml', encoding='utf-8', xml_declaration=True)
    S._netconvert(dst)
    m = json.loads((src / 'manifest.json').read_text())
    m.update(network_sha256=S._digest(dst / 'network.net.xml'),
             note=f'COPY of la-sandbox-net-02 with {", ".join(WIDEN)} widened to {lanes} lanes (test only)')
    (dst / 'manifest.json').write_text(json.dumps(m, indent=1) + '\n')
    return dst

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--lanes', type=int, required=True)
    print(make(ap.parse_args().lanes))
