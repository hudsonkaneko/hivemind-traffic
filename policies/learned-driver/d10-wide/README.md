# Learned driver d10-wide

The best imitation network of the learned-driver goal (documentation/learned-driver-goal-v01.md, record in
documentation/learned-driver-record-v01.md, round 10). It copies the rule driver `rule:hivemind-v20-ramp` on the LA
loop and its four ramps. SUMO, kinematic.

| File | What it is |
| --- | --- |
| `policy.npz` | the network, loaded with `traffic.learned_driver.Network.load` (numpy only). sha256 `b32d12d69600367090740883925890bac4f366af59ae7f58ddc8feb909da1508` |
| `fit-meta.json` | the fit's settings and the 54 sample files it was fitted on (the network's own `meta`, without the input means and spreads) |
| `fit.log` | the fit's loss by epoch |
| `rollouts-round10.json` | the round 10 rollout jobs (`experiments/learned_driver_run.py batch`) |

- **Inputs:** `scene14`, 635 values: the environment's 121-value observation of the car (now, 0.5 s and 1.0 s
  earlier) and the scene, plan, speed, curve and merge inputs that `traffic/learned_driver.py` describes.
- **Outputs:** the change of the acceleration request (units of 0.3 m/s^2 around the car's measured acceleration)
  and three lane scores (right, keep, left), masked by the moves the observation allows.
- **Layers:** a first stage (635 - 512 - 512 - 10) that gives the acceleration the rule driver wants, then the main
  layers (638 - 512 - 512 - 4).
- **Fit:** 4,211,985 decisions (48,587 left out), 40 epochs, from random weights, by
  `experiments/learned_driver_run.py fit ... --inputs scene14 --wanted --forced --ceiling --aux 0.5 --hidden 512,512
  --epochs 40 --batch 2048 --event 10 --urgent 3 --threads 16`.
- **Where it stands:** no collision in 112 development and confirmation runs at 80 policy cars of 2,000; failed
  confirmation set B on two marks (NW loop slow trips, one loop check on one seed). At 2,000 policy cars of 2,000 it
  collided three times in one 180 s run. It does not choose lanes toward a goal: the rule driver it copies did not.
- **Not in the repository:** the sample files (about 4 GB, under `outputs/learned-driver/d6` to `d10` on the
  workstation).

Drive it: `python experiments/learned_driver_run.py loop --seed 873 --name check/d10 --network
policies/learned-driver/d10-wide/policy.npz`.
