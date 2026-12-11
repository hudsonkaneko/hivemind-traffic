"""speed_probe with a ramp-driver setting changed for the experiment only (no repo edit)."""
import sys, json
import os; sys.path.insert(0, os.environ.get('SIMROOT', '/home/user/integ'))
from traffic import ramp_driver
patch = json.loads(sys.argv.pop(1))
v3p = patch.pop('_v3', {})
from traffic import v15_rule_expert
v15_rule_expert.SETTINGS.update(v3p)
ramp_driver.RAMP_V20.update(patch)
print('patched RAMP_V20', patch, flush=True)
sys.argv[0] = '/home/user/work/speed_probe.py'
exec(open('/home/user/work/speed_probe.py').read())
