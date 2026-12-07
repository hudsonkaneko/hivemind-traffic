# How people merge: what the studies say, and the "5 mph" question

December 6, 2026. A reading note, not a result: nothing was run in SUMO and nothing is changed.

The user: "if it collides, then cant we just have it learn to slow down very little like 5 mph max? actually
research any papers that study merging and how humans end up doing it so smoothly".

## How each source was read

"Full text" means the paper's own text was read in this session. "Fetch report" means a helper read the paper's
HTML copy and reported its numbers; "search summary" means only a search result's summary was read. Anything not
"full text" should be checked in the paper before it is cited in ours.

| Source | Read as | What it is |
|---|---|---|
| van Beinum, Farah, Wegman, Hoogendoorn (2018), "Driving behaviour at motorway ramps and weaving segments based on empirical trajectory data", Transportation Research Part C 92 | Full text (author manuscript) | Helicopter video of 14 Dutch ramps and weaving sections, every car's path |
| Marczak, Daamen, Buisson (2013), "Merging behaviour: Empirical comparison between two sites and new theory development", Transportation Research Part C 36, 530-546 | Full text | Every car's path at two ramps in congested traffic: Bodegraven, Netherlands (377 merges) and Grenoble, France (242), with 217 gaps the drivers passed up |
| Schakel, Knoop, van Arem (2012), "LMRS: An Integrated Lane Change Model with Relaxation and Synchronization", TRB 2012 (Transportation Research Record 2316) | Full text (conference version) | A lane change model built on what the Dutch ramp data shows, fitted to a Dutch motorway |
| Holley and others (2024), "Modeling the Lane-Change Reactions to Merging Vehicles for Highway On-Ramp Simulations", arXiv 2404.09851 | Full text | Roadside lidar at eight US on-ramps (the HOMER data) and the German exiD drone data: what the car behind a merging car does |
| Wang, Wang, Yuan, Li and others (2021), "On Social Interactions of Merging Behaviors at Highway On-Ramps in Congested Traffic", arXiv 2008.06156 | Full text, skimmed | 1,077 merges in congested traffic in China (INTERACTION data) |
| Keane and Gao (2019), "A formulation of the relaxation phenomenon for lane changing dynamics in an arbitrary car following model", arXiv 1904.08395 | Fetch report (about 60% of the text) | A model of "relaxation", fitted to NGSIM paths |
| Lin, McPhee, Azad (2019), "Anti-Jerk On-Ramp Merging Using Deep Reinforcement Learning", arXiv 1909.12967 | Fetch report | A learned ramp car, acceleration only |
| Bouton, Nakhaei, Fujimura, Kochenderfer (2019), "Cooperation-Aware Reinforcement Learning for Merging in Dense Traffic", arXiv 1906.11021 | Fetch report | A learned ramp car that guesses whether each driver will give way |
| Holley and others (2023), "MR-IDM: Merge Reactive Intelligent Driver Model", arXiv 2305.12014 | Fetch report | 2,400 merges recorded from an instrumented car at 16 US on-ramps (401 used) |
| Siebinga, Zgonnikov, Abbink (2023), "Merging in a Coupled Driving Simulator: How do drivers resolve conflicts?", arXiv 2308.04842 | Fetch report (about two thirds of the text) | Pairs of people merging against each other in a simulator |
| RACE-SM (2024), arXiv 2403.03359 | Fetch report, partly a summary | A learned ramp car rewarded for the other cars' gain too |
| AASHTO Green Book ramp guidance | Search summary of a Nebraska DOT report and NCHRP Report 730 quoting it | The design standard for ramps |
| Kondyli and Elefteriadou (2009-2011); Choudhury, Ramanujam, Ben-Akiva (2009) | Search summaries | Field and NGSIM models of the merge decision |
| Laval and Leclercq (2008); Duret and others (2011); Daamen, Loot, Hoogendoorn (2010) | As cited by van Beinum and by Keane and Gao | The first studies of relaxation |

The four papers after the first were added later the same night, after the user asked for at least two more.
Not read, though looked for: the Sustainability 2022 NGSIM study of merge speed and the 1967 Highway Research
Record study of merging (the sites refused the fetch); Daamen, Loot and Hoogendoorn (2010) itself. NCHRP Report 730's own chapter of observed merge speeds was not reachable either.

## What people do

1. **They arrive at about the lane's speed.** Ramps are designed for it. NCHRP Report 730 gives the basis of the
   acceleration lane's length as merging cars entering "at a speed approximately equal to the running speed of
   the freeway", and a Nebraska DOT report quotes the 2004 Green Book as asking that drivers reach within 5 mph
   (10 km/h) of the freeway's speed before the merge point. So the user's "5 mph" is the road designers' own
   number. (Both read as search summaries.)
2. **They merge early and do not wait for a big gap.** In the Dutch helicopter data most merges happen in the
   first quarter of the acceleration lane (73 to 90% depending on the kind of site and how busy it is). The mean
   gap they merge into, measured between the two cars they go between, is 3.95 s at the busy on-ramp (322
   merges) and 6.36 s at the quiet one (212 merges).
3. **They accept a short distance to the car ahead and let it grow afterwards.** This is "relaxation". In the
   Dutch data the merging car's time behind the car ahead averages 1.5 s at the moment of the merge and 1.7 s ten
   seconds later (166 merges; its speed goes from 84 to 86.5 km/h). Earlier studies cited there found very short
   distances at the merge that grow over about 15 s (Duret and others on NGSIM). Keane and Gao fit the time it
   takes on NGSIM: median 8.7 s with one following model, 15.3 s with another.
   Schakel, Knoop and van Arem put it in one sentence: "in reality, drivers will mostly apply small decelerations
   and will accept smaller time headways for some time". Their model follows at 1.2 s normally and lets a car
   that has just changed lane, and the car now behind it, follow at 0.7 s (taken from the Dutch ramp data; 0.56 s
   after fitting), growing back over 20 to 30 s (25 s after fitting).
4. **A following model without relaxation brakes too hard.** Keane and Gao: such models react to the short
   distance "by decelerating too strongly"; fitted to NGSIM, the plain model gives believable paths for 57% of
   cars and the one with relaxation for 77%.
5. **The car behind reacts to a car that is still moving over.** Holley and others model the car behind as
   reacting to how fast the merging car looms and how far to the side it still is, and show the plain following
   model braking past -2.5 m/s^2 where it has no such reaction. In the Dutch data, in flowing traffic, the car behind shows no measurable slowing in the 10 s
   before someone merges in front of it: the merging car fitted in without needing help.
   When the car behind does react, it stays in its lane: it kept its lane in 3,331 of 3,411 US cases (97.7%) and
   647 of 702 German ones (92.2%), and changed lane in 3.3% overall (Holley and others 2024). In congested
   traffic in China the car behind slowed and left room in 789 of 1,077 merges and closed the gap in 288 (Wang
   and others).
6. **Who goes first is settled early and held.** In the simulator study who goes first is predicted by the
   projected headway and the speed difference at the start; drivers held an acceleration between a few decision moments, and most pairs
   cooperated from the start. Kondyli and Elefteriadou sort merges into free, cooperative and forced, and
   Choudhury and others model the driver choosing one of those plans before acting on it. (Search summaries.)

7. **They line up with the gap before they move over.** Schakel and others call it synchronization: a driver
   who wants to change lane first follows the car it will end up behind, while still in its own lane, braking no
   harder than a comfortable rate (1.67 m/s^2, 2.09 after fitting); the car behind in the other lane opens room
   under the same limit.
8. **The gap is not judged by its size alone.** At the two congested ramps drivers passed up gaps larger than
   the one they then took, so a single smallest-gap threshold does not describe them. What predicts taking or
   passing a gap (in more than 98% of 836 gaps) is the gap's length together with the speed difference between the merging
   car and the car that would be behind it, plus, at one site each, the distance left on the lane and the speed
   difference between the two cars of the gap (Marczak, Daamen, Buisson).

## What this means for our cars

- **Our driver does the opposite of 1 and 6.** In the staged scenes `rule:hivemind-v09-ramp` reaches 43 mph on
  the ramp beside a 33 mph lane, arrives beside a car, and settles who goes first by braking at the merge point
  (documentation/merge-drive-v01.md).
- **Our rules forbid 3.** The environment holds every car of ours to 1.5 s behind the car ahead at all times,
  and the benchmark's stable-merge check wants 1.5 s for the 8 s after the merge. A person's merge is closer
  than that at first. This is a fact about the grading, not a proposal to change it.
- **Our driver has no 7.** It tests the gap at the merge point without having lined up with it. Point 7 is a
  published, fitted recipe for exactly the "slow very little" merge: choose the car to follow about 9 s out,
  follow it from the ramp at 0.6 to 0.7 s growing to normal over about 20 s, and never brake harder than about
  2 m/s^2. In the table below that is the 0.5 s row.
- **Point 8 says matching speed buys small gaps.** Our gap rules look at distance and time only.
- **SUMO's cars do 4, not 5.** They follow a plain model: no relaxation and no giving way to a car that is
  still on the ramp. That is the hard braking behind our car in the staged scenes, and it is why the live
  scene's closer SUMO drivers helped.

## The "5 mph" question, worked on our scenes

Arithmetic on the merge drive's scenes (Adams ramp, cars placed 9 s before the merge), no simulation. The worst
case is the ramp car arriving exactly beside a car. To take the place behind that car instead, it has to arrive
later by the car's length plus the distance it will follow at.

| Following the car ahead at | Noticed 9 s out | Noticed 6 s out | Noticed 3 s out |
|---|---|---|---|
| 0.5 s | 3 mph slower on average, about 5-6 at the lowest | 5, about 7-9 | 8, about 12-17 |
| 1.0 s | 5 mph, about 8-10 | 7, about 11-14 | 12, about 18-24 |
| 1.5 s (our rule) | 7 mph, about 10-14 | 9, about 14-19 | 15, about 23-31 |

(45 mph lane; the 33 mph lane is about 1 mph lower on average. "At the lowest" assumes the car eases off and
eases back to the lane's speed by the merge point.)

Read:

- **Slowing by about 5 mph is enough if two things hold:** the car starts adjusting about 9 s before the merge,
  and it may follow at about half a second to a second at the moment of the merge, growing afterwards. That is
  what people do (points 3 and 6).
- **Under our 1.5 s rule it is not enough,** and in most of the scenes there is no place to take at all: between
  two cars 2.0 s apart there is 0.94 s on each side of our car, and 1.44 s at 3.0 s apart.
- **Starting late is what makes the braking hard.** The same move noticed 3 s out costs three times the speed.
- **A cap alone repeats the floor test.** The 80% floor collided because it took the brake away without moving
  the decision earlier. "At most 5 mph" has to come with "decide early"; then the cap is rarely reached.

## For a learned driver, what the papers reward

- Lin, McPhee and Azad's ramp car has almost our action range (-4.5 to +2.6 m/s^2). Its reward aims at the
  middle of the gap at the mean speed of the two cars, and charges for the braking of the car behind and for
  jerk. A small jerk charge cut jerk by 73% (5.68 to 1.52 m/s^3) with no collision in about 19,000 test merges;
  a large one caused collisions, because the car could no longer brake when it had to.
- Bouton and others keep a running guess of how likely each driver is to give way and plan on it; their learned
  car alone still collided in 2% of dense merges and they say a separate safety layer is needed.
- RACE-SM weighs the other cars' gain equally with its own and reports no collision in 100 merges at that
  setting (from a summary of the paper).

None of these is built here. They are the closest published designs to "slow very little, and learn it".

## Added December 7: how automated-merging methods settle the order

A second reading, of the control papers rather than the studies of people (Rios-Torres and Malikopoulos 2017;
Wang, Wu, Boriboonsomsin and Barth 2019; Chen, van Arem, Alkim and Wang 2021; the review by Zhu, Easa and Gao
2022; and others), is in `documentation/ramp-commit-driver-v01.md`, section 2, with how each was read. In one
line: the merge order is decided once, by arrival at a control zone, and kept; cars on the same road keep their
order; a car's place is "behind that car", followed from before the lanes meet, so it reaches the merge at that
car's speed; and all of them assume every car is automated.
