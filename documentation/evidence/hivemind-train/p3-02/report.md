# Hive-mind training step p3-02 (ledger phase hivemind-3)

SUMO only, this track's training rows. Each line is one iteration of one seed: the policy drove a batch of training rows with its choices drawn at random. "Return" is the mean over the batch of the episode's score less the rule driver's on the same row, in seconds (above 0: better than the rules).

- **Charged:** 118.5 s and 167,556 decisions on 16 workers (complete).

## Seed 1

| Iteration | Episodes | Return (s) | Gates (rules) | Events (rules) | Choices | Differ from the rules | Chance of asking | Chance of offering | KL to imitation |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 8 | -0.111 | 6 (6) | none (none) | 51 | 9 | 0.8807 | 0.8808 | 0.0 |
| 1 | 8 | +0.195 | 6 (6) | none (none) | 76 | 9 | 0.8808 | 0.8808 | 0.0 |

## Seed 2

| Iteration | Episodes | Return (s) | Gates (rules) | Events (rules) | Choices | Differ from the rules | Chance of asking | Chance of offering | KL to imitation |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 8 | -0.138 | 7 (7) | none (none) | 56 | 8 | 0.8808 | 0.8808 | 0.0 |
| 1 | 8 | -1.119 | 7 (8) | none (none) | 95 | 7 | 0.8808 | 0.8808 | 0.0 |

## Seed 3

| Iteration | Episodes | Return (s) | Gates (rules) | Events (rules) | Choices | Differ from the rules | Chance of asking | Chance of offering | KL to imitation |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 8 | -0.388 | 6 (6) | none (none) | 81 | 15 | 0.8808 | 0.8794 | 0.0 |
| 1 | 8 | +0.0 | 7 (7) | none (none) | 66 | 7 | 0.8808 | 0.8808 | 0.0 |

## Policies

- Seed 1: `rule:hivemind-pol-g-5d12d353dee54bec` (imitation: `a9a7a2570d4fcae3`)
- Seed 2: `rule:hivemind-pol-g-347bac6a89a0dbbe` (imitation: `0431a0cb255571b4`)
- Seed 3: `rule:hivemind-pol-g-ac88f9aacbea1ce4` (imitation: `87925ddff397138e`)
