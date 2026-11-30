# Acceleration lane, step A0: what fits beside the two LA merges

Step A0 of [the acceleration-lane plan](../../highway-merge-accel-lane-plan.md), approved with decision v16-11 ("Yes,
start A0–A2", November 30, 2026). It only reads the model: no model file, network, case or result changed. The full
record, with a 1 m profile of each stretch, is [`a0-measure.json`](a0-measure.json).

## Method

- **Read:** `highway_usd/la_10_110/la_10_110_flat.usdc` (sha256 `6a6b3a96…`) and its `lanegraph.json` (`0fa1f197…`),
  with Isaac Sim's python and pxr. Nothing was written. All 221 meshes in the two windows have identity transforms.
- **Frame:** stations in metres along the right through lane's centreline from today's merge point (the start of the
  merge way); offsets in metres to the right of that centreline; heights relative to it.
- **Sampling:** every face edge of every freeway roadway, street tile and sign mesh near each corridor, sampled every
  0.25 m and binned per 1 m station. (Mesh vertices alone are metres apart and left gaps.)
- **What counts as in the way:** the nearest geometry right of the right lane's edge (1.83 m) whose height is within
  ±6.2 m of the lane (the model's deck-to-deck clearance). A street entirely 4.4 m or more below (the model's vehicle
  envelope) doesn't count: it passes under today's deck the same way.
- **What a design needs at each station:** either today's barrier face at or beyond the new lane's edge plus the
  shoulder, or room for that face plus a new 0.60 m barrier (the model's barrier base). The lane is 3.66 m wide (the
  model's lane width) and narrows linearly to nothing along a 91.44 m (300 ft) taper.
- **Two shoulders:** the model's own (its barrier face is 2.40 m beyond the lane edge) and a narrow 0.84 m one.

## Results

| | Northbound (Pasadena) | Southbound (Adams) |
|---|---|---|
| Lane starts (the model ramp is 3.66 m out) | −12.5 m | −35.1 m |
| Model ramp kept before that point | 362.8 of 375.8 m | 196.3 of 231.6 m |
| **Model shoulder:** full width ends | **+153.6 m (166.1 m long)** | **+110.6 m (145.7 m long)** |
| Model shoulder: taper ends, length in all | +245 m, 257.5 m | +202 m, 237.1 m |
| Narrow shoulder: full width ends, in all | +192.6 m, 296.5 m | +149.6 m, 276.1 m |
| What binds | the connector's deck, +239–241 m | a 3 m barrier gap, +157 m |

**Chosen:** the model's shoulder, so a new lane looks like the road beside it. SUMO (step A1) gets only the full-width
part, because SUMO has no taper: a lane of 166.1 m northbound and 145.7 m southbound, ending at a lane drop.

**What binds:**
- **Northbound:** the two-lane connector (`motorway_link_27767404`). Its deck runs level with the mainline, 5.0–5.1 m
  right of the right lane's centre, from about +239 m. Today's right barrier ends at +229 m, where the two decks
  meet. So the taper's last 15 m or so run where the connector joins, which step A4 would have to shape. This refines
  the plan's lane-centre estimate (about 245 m in all): the decks allow 257.5 m in all.
- **Southbound:** at +155 to +157 m, today's right barrier (face 4.23 m) ends and a shared barrier (face 6.45–6.53 m)
  begins, with no barrier in the 3 m between. There, the nearest geometry is the next link's deck
  (`motorway_link_519489598`), level with the road and 6.66–7.35 m out. Read as an opening, that gap binds at +157 m
  (the result above). Read as barrier, the model-shoulder lane could run to +121.6 m (11 m more) and the narrow one to
  +259.6 m. The build uses the first reading: it's the one the mesh shows, and it's the shorter lane.

**Against earlier lengths:** both are shorter than round 18's modelled 250 m and plan v12's 266 m. They're also
shorter than the 1,200 ft (366 m) plus taper that an FHWA handbook calls desirable for high-volume merges. They are
what fits beside the model's roads without moving another roadway.

## What step A4 would touch

Only if the SUMO check (A3) shows a gain. These are the prims whose stations overlap the lane, taper included (5 m
margin), and that reach right of the right lane's edge. Every path is under `/World/Freeway/<roadway>/`.

| Site | Roadway | Prims | Stations | Notes |
|---|---|---|---|---|
| NB | `CA_110_11340357200` (mainline before the merge) | Deck, Structure, PaintWhite | −22 to 0 m | |
| NB | `CA_110_11340357201` (merge way) | Deck, Barrier, Structure, PaintWhite, LightPoles | 0 to +363 m | The right barrier and deck edge move out, and the light poles on the right edge (meshes 0.98–4.66 m right, arms included) |
| NB | `motorway_link_113403564` (the ramp's last piece) | Deck, Barrier, Structure, PaintWhite, PaintYellow, Piers | −24 to 0 m | The ramp's right barrier near the merge moves out |
| NB | `motorway_link_27767404` (connector) | Deck, Barrier, Structure, paint | from +176 m | Binds at +239–241 m; the taper's tail meets its gore |
| SB | `CA_110_113403570` (mainline before the merge) | Deck, Structure, PaintWhite | −120 to 0 m | |
| SB | `CA_110_113403573` (merge way, first 36.5 m) | Deck, Barrier, Structure, PaintWhite, LightPoles | 0 to +36.5 m | **A bridge** (layer 1) over a street 5.3–6.5 m below (`Tile_9_9`): the lane needs bridge deck and structure here |
| SB | `CA_110_113403566` (merge way, rest) | Deck, Barrier, Structure, PaintWhite, LightPoles, Piers | from +36.5 m | Light poles on the right edge (meshes 0.97–4.66 m right, arms included); the shared barrier at +158 to +190 m |
| SB | `motorway_link_123561870` (the ramp's last piece) | Deck, Barrier, Structure, PaintWhite, PaintYellow, Piers | −120 to 0 m | |
| SB | `motorway_link_519489598`, `motorway_link_1343737681` (the next links) | Deck, Barrier, Structure, paint | +80 to +226 m | Bind at +157 m; not edited |

The JSON lists each prim with its station, offset and height ranges.

## Sources for the taper

- 300 ft as AASHTO's taper for parallel entrances: the [TxDOT Roadway Design Manual, 15.7.7 Ramp Terminal Design](https://www.txdot.gov/manuals/des/rdw/chapter-15-grade-separations-and-interchanges-/15-7-ramps---direct-connectors-/15-7-7-ramp-terminal-design.html)
  and the [National Academies Press text](https://www.nap.edu/read/22743/chapter/4). Both are secondary to the AASHTO
  Green Book itself, which wasn't read.
- 1,200 ft plus taper for high-volume merges: [FHWA, Handbook for Designing Roadways for the Aging Population, chapter 3](https://highways.dot.gov/safety/other/older-road-user/desk-reference-handbook-designing-roadways-aging-population/chapter-3).

## Not checked

- Sight distance, signing and the paint layout of a real design.
- Whether the southbound barrier gap is real or a modelling artifact (the result above takes the shorter reading).
- Anything the model's generator would do. It isn't in the repository, so A4's checks would have to stand in for its own.
