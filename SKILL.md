---
name: pcb-routing
description: Use when routing, re-routing, cleaning up, checking or placing parts for copper on any KiCad PCB, old or new (45-degree rules, compact 90s, jogs, kinks, staircases, 90-degree corners, connector clearance, autorouting, Freerouting). The owner's standard and method, with its own checker and corner-fixing tools.
---

# PCB routing: rules and method

The owner's standard for every KiCad board. It stands on its own: the rules are here, the tools are in `scripts/`, and nothing
needs another project's checkout. Numbers from past boards are examples.

| File | What it is |
|---|---|
| `scripts/check_board.py` | measures any board against section 1; plain Python, reads only |
| `scripts/lengthen_corners.py` | fixes compact 90s, checked with DRC; KiCad's Python; writes a new file |
| `scripts/check_fab.py` | checks a finished JLCPCB package (Gerber zip, BOM, CPL) without the code that made it: layers, outline, hole counts, side, position, pin 1; plain Python, reads only |
| `scripts/trackgeom.py`, `kicad_board.py`, `test_tools.py` | the geometry rules, the board reader, the tools' tests |
| `references/lessons.md` | what past boards taught; read it before placement, a router run or a cleanup |
| `references/freerouting.md` | Freerouting's traps, if it is ever used again |
| `scripts/leftover_grid.py` | maps a board's unrouted connections on a grid (default 10 mm), with each cell's median airline, to find placement clusters (and tell them from traffic passing through); plain Python plus kicad-cli |
| `scripts/bus_ilp.py` | chooses FPGA pins and paths of a wide bus together, exactly, on two layers with 45-degree rules in the model (needs scipy); try it before a router when pins may be swapped |
| `scripts/bus_fan.py` | a planar 45-degree fan between two connector rows with the same pin order, on one layer; try it before any router on a cable adapter or carrier |
| `scripts/diffpair_z.py` | impedance of an outer-layer pair or single track from a 2D field solution, or the width for a target; needs numpy; for layout, the fab's calculator decides before an order |
| `scripts/bga_escape.py` | how many routing layers a BGA needs, from a ball map or a board; run it with the planned ball use before the layer count and pinout are fixed; plain Python, reads only |
| `references/code/diagnose_leftovers_lenice.py` | why each open connection stays open: pin escape or corridor, blocked by routed or by fixed copper (placement), with the blocking nets and layers; uses `grid_route_lenice.diagnose_open` |
| `references/code/grid_route_2layer.py` | the same router for a board with two signal layers, keep-outs and copper that is already fixed; with `route_core_2layer.c` |
| `references/code/` | copies of the A* routers and cleanup passes, to adapt; `grid_route_lenice.py` has negotiation with a plateau stop, exact resume (history saved), last-mile rip-up and the per-net via optimiser; `place_lenice.py` has the local placement mode for adding a block |

**Start here**
- **Older board:** run `python3 scripts/check_board.py <board.kicad_pcb>` first and report the counts. Change nothing until the
  owner says so: boards that are ordered or built usually stay as they are. To fix one: `lengthen_corners.py`, then redraw
  what it prints as left (section 5), then the checker and DRC again.
- **New board:** write `pcb-routing.json` beside the board before placement (critical nets, ports, fixed vendor copper; the
  format is in `check_board.py`), follow section 3, and run the checker after every stage.
- `check_board.py` does not replace KiCad's DRC. Run both.
- **Before an order:** make the fab package, run `scripts/check_fab.py` on it, and read "A fab package" in `references/lessons.md`.

---

## 1. The standard (binding on every board)

In the owner's words:
- "stick to 45deg turns in all cases where possible, dont make multiple <45deg to make a turn" (ralice)
- "route in clean 45-degree steps only, never small (< 45 degree) bends along the way" (insanemembrane)
- "no Freerouting, handroute to same standard" (webadf rev D)
- "I think we should try to make the skill able to route the last connections too, the goal was always to make this skill do it - even if it took many hours." (lenice, 2026-12-18). The skill's tools must close a board to 0 unrouted on their own: no hand routing, and no per-connection hand-placed geometry. Close leftovers with general, deterministic algorithms in the router (wider rip-up, shoving, layer swaps, scripted part nudges within the placement rules), tuned per board by parameters only. Long run times are acceptable.
- "point is that we end up with a skill that can route fairly advanced boards by itself and simpler ones, reasonably quick too. Think the wifirom, wififloppy and friends territory." (2026-12-18). Target: a 6-layer, ~700-net board fully routed unattended, even if it takes days; a small 2-4 layer adapter board (an RP2350 plus flash, level shifters and one or two connectors) fully routed in minutes to an hour. Size run settings to the board: stages, rounds and rip-up effort scale with net count and congestion; don't run a large board's recipe on a small one.
- "see if you can follow fan out to reduce layers" (2026-12-30, about a commercial module whose outer BGA rings leave on the top without vias). Plan a BGA that way: outer rings on the top with no via, vias only for the inner rings, balls chosen by where their nets go, `scripts/bga_escape.py` before the layer count is fixed (`references/lessons.md`, "BGA fan-out").

A finished board, measured on the whole board including fan-out copper:

| Check | Target |
|---|---|
| off-45: a segment not at a multiple of 45 degrees (tolerance 0.5 degrees) | 0, except the segments of a pinned drifted turn (below) |
| acute: a bend whose total turn is over 90 degrees | 0 |
| kink: a bend whose total turn is not 0 or 45 degrees, nor a pinned drifted turn of 36-54 degrees | 0 |
| hairpin: a merged bend of 90 degrees or less that hides a raw turn over 90 degrees (for example +135/-135 round a tiny segment) | 0 |
| jog: a +45/-45 pair of turns whose middle segment is under **0.5 mm** | 0 |
| compact 90: two 45-degree turns the *same* way with a middle under **0.5 mm** (trackgeom alone does not see it; check the run between any two consecutive turns) | 0 |
| 90-degree bend (a single 90-degree turn; must be two 45-degree turns) | **0, no exceptions** (owner, 2026-12-10: "90 deg angles are not allowed") |
| drifted turn: a single turn within ±20% of 45 degrees (36-54 degrees), last resort only | as few as possible; never two within 0.5 mm of each other (that adds up to a 90 or a kink); each pinned with net, layer, position, angle and reason (owner: "a percentage drift from 45deg if needed, as long is it's not going all the way to 90deg") |
| staircase: 3 or more bends in one chain whose straight runs are each under **1 mm** | 0 on critical and clock nets; a quality item elsewhere |
| KiCad DRC (zones refilled first) | 0 errors, 0 unconnected |

**90-degree corners are never a leftover**, not even in fixed copper: re-route or move the neighbour.

**Leftovers.** A leftover is allowed only when it cannot be removed without moving other copper, or when it sits in
fixed copper (for example a vendor's regulator pattern). Each one is listed in the board's notes, or in a pinned JSON
file that a test checks, with its net, layer, position and reason. A test must fail on a new leftover, and also on a
pinned one that has gone.

**Not turns.** Two tracks that meet inside a pad form a pad joint, not a turn. Turns are measured only at free nodes:
a node that is not in a pad, not on a same-net via, and has exactly two segments.

---

## 2. Geometry definitions (use one implementation everywhere)

The implementation is `scripts/trackgeom.py`, run through `scripts/check_board.py`. It is pure Python, so tests and pcbnew scripts
can share it. A project that needs it in its own tests copies `scripts/` and names this skill as the source. Older copies
(ralice's `trackgeom.py`, webadf's `check45.py`) miss some of section 1.

- Segments shorter than 10 um are collapsed into a single node. Endpoints closer than 10 um are clustered by distance,
  not by rounding.
- Chains run between terminal nodes: pads, same-net vias, and nodes with anything other than exactly two segments.
  A joint anywhere in a same-net via's copper counts as that via, even off its centre.
- Consecutive turns separated by a segment shorter than the track width count as one bend, and their signed turns are
  summed. Hairpins are still caught on the raw turns.
- The jog limit is 0.5 mm (`JOG_MAX`). The staircase limit is 1 mm per run (`STAIR_SEG_MAX`): about three track
  pitches, and twice the jog limit, so a deliberate 45-degree chamfer pair is not flagged.
- Do **not** use "segment shorter than its own width" as the kink limit. It lets a 0.2 mm jog on a 0.15 mm track pass
  (lenice found this out).

---

## 3. Pipeline

1. **Board from code.** Placement, outline, planes and netclasses come from a generator script; the board file is never
   edited by hand. Design rules live in the generator, along with a `.kicad_dru` file for any custom rules.
   When a schematic change adds a block to a placement that routing has already proven, place the block locally and
   don't re-anneal the board (lenice 5R10, 2026-12-15; `references/code/place_lenice.py`, "local" variants):
   1. Keep the base placement CSV.
   2. Lift only the small non-decap parts centred in the block's window. Never lift an existing IC's decaps.
   3. Place the new ICs, then their pin-side parts (series resistors, regulator inductor), then their decaps, trying
      the other side under the IC first.
   4. Put each lifted part back at the nearest legal spot.
   5. Pass the placement gates, run a smoke route of the window, then do one fresh full run.
2. **Fan-out.** For a BGA, plan pins, rings and layers first (`scripts/bga_escape.py`; no vias under the outer rings). Escape stubs and vias come first, made 45-degree themselves (straight, or straight-diagonal-straight; never an L, which is a 90-degree corner)
   and locked. Check every pad is reached (lenice: 689 of 689). A pour stub must become fixed copper, or carry keepouts for other nets, because a zone gives way to
   tracks routed later.
3. **Route in stages**, one net group at a time, freezing each stage's copper before the next:
   1. critical (clocks, short-length groups);
   2. clock switches and other timing groups;
   3. buses that must stay together (SRAM or SDRAM address and data);
   4. power at class width;
   5. multi-pin nets;
   6. everything else.
4. **Close the leftovers** (lenice 2026-12-14; numbers in `references/lessons.md`):
   1. negotiate, and stop at the plateau: three rounds without a new 2% low in conflicts, at most about 14 rounds;
   2. last-mile rip-up on what is still failing (section 4);
   3. the per-net via optimiser;
   4. straighten, then repair the planes;
   5. a second last-mile pass on whatever the repair left failing.
   6. Then close on the saved board (lenice `--from-board --close`, a checkpoint after every kept gain). Run
      `diagnose_leftovers` first, then cheap tries over every open net before dear ones: crossed at 1x and 5x caps,
      then the others. Stop at saturation: a pass without a kept try, or dense clusters and fixed blocks in the
      diagnosis (`references/lessons.md`, "When to stop closing").
5. **If leftovers remain, look at placement, not the router.**
   1. Run `scripts/leftover_grid.py` on the result.
   2. If the leftovers cluster in one or two cells, build a placement variant that spreads only that spot: an escape
      ring of 1.5-2 mm round the crowded parts, more via room, and decaps allowed onto the other side. First check
      the cell's median airline: a cell whose leftovers are long airlines (marked "passing through") is not a
      crowded spot, and a spread there did not help (lenice 5R11).
   3. Rank it against the current placement with a smoke test of that area: last-mile plus via optimiser, the
      same window and the same starting state.
   4. Run the whole board again only if the variant is clearly better, meaning fewer failing with vias within +5%.
   5. Change one variable per full run. A full run takes 10-20 h on a dense board.
   6. Compare full runs at the same negotiation depth. A round cap that stops one run while its conflicts are
      still falling makes that placement look worse than it is (lenice d39, 2026-12-15: cut at 14 rounds with 239
      conflicts and still falling, against d36's 191 after 25 rounds). Resume the capped run from its saved
      negotiated state until the plateau stop fires, then compare.
6. **Clean up** after every stage, not only at the end (section 5).
7. **Check** (section 6). Write the board only when the result has 0 unconnected and DRC did not get worse.
8. **Reproducible.** The same board in must give the same copper out, byte-identical. A test rebuilds the board and
   compares it with the committed one.

---

## 4. The router: a deterministic 45-degree grid A*

The base is `references/code/astar_router_ralice.py`; `route_lenice.py` with `route_core_lenice.c` is the faster one with
negotiation. They run under KiCad's Python (pcbnew).

- A* on a grid of 0.05 mm (0.025 mm where pins are fine), over the routing layers only. Plane layers are never
  routing layers.
- Segment directions: the eight multiples of 45 degrees (so a segment may run horizontal, vertical or diagonal; a *turn* between segments is a different thing). **The search itself allows only 45-degree turns**: the A* state carries the direction it arrived in, a step may change direction by 0 or 45 degrees only, and a turn needs a straight run of at least the jog limit (0.5 mm) since the previous turn. So a 90-degree corner, a jog or a staircase cannot be produced; do not rely on mitring afterwards. **Drift fallback (last resort):** only for a connection with no strict-45 route after rip-up, re-search that one connection allowing a single turn of 36-54 degrees (±20% of 45) at one spot; never a 90, never two drifted turns within 0.5 mm; record each one (net, layer, position, angle, reason) in the pinned list. There is a cost per 45-degree bend: 1.0 mm-equivalent, so two bends
  (a jog) cost more than a short detour. There is a cost per via: 1.5 mm-equivalent.
- A cell is open to a track only when its centre keeps the netclass clearance, plus half the track width, plus a 5 um
  margin, from all other copper. That includes other nets' copper, keepouts and the board edge clearance. A via cell
  must also keep its ring clear on every routing layer, and its drill clear of every other drill by the hole-to-hole
  distance.
- The search window is the box round the two ends plus about 8 mm.
- **Rip-up:** a PathFinder-like FIFO queue, with a rising cost on nets that have already been re-routed, and a cap on
  the number of reroutes. Lesson from ralice: naive rip-up cycles (60-120 reroutes, with the SDRAM nets displacing each
  other), and higher rip costs alone did not stop it. When that happens the cause is placement or pinout, not the
  router. Plan placement and pinout together (ralice's fourth ruling).
- **Use negotiated congestion (PathFinder proper), not FIFO rip-up, on a dense board.** lenice: dropin-style rip-up
  cycled (100-200 nets queued for thousands of reroutes). Negotiation converged: every net is re-routed each round
  through shared space, with a present-congestion cost that rises per round and a history cost on cells that stay
  contested. Conflicts fell 373 -> 139 over 25 rounds and failing connections 215 -> about 100. It is slow (about
  3 h for 25 rounds on 1642 connections) and flattens out; raising the present cost faster did not help.
- **Things that did not help on lenice:** a higher via cost (3.0 against 1.5: 28% fewer vias, a few percent more
  failures, before last-mile rip-up existed; with last-mile on, 2.25 against 1.5 gave 46 against 48 unrouted and
  12.6% fewer vias, lenice d37); keep-complete (never accept a less complete re-route: 107 against 74 left); restarting negotiation on
  a settled board (206 -> 241 nets in conflict). None of them replaces placement.
- **Present-cost cap.** When conflicts stay flat at the cap, the board is over capacity. Raising the cap (lenice: 3.0
  to 6.0) gained only 222 → 209 conflicts by round 20. Stop at the plateau and move to last-mile.
- **Last-mile rip-up.** For each connection still failing:
  1. Rip the other nets' copper in a growing box round it (where it crosses others, then boxes of 1, 3 and 6 mm).
  2. Route the failing connection first, then re-route the ripped nets.
  3. Keep the result only if the board's failing count falls; otherwise restore the snapshot exactly.
  4. Never rip frozen nets.

  lenice: 176 → 58 failing in 3.4 h.
- **Per-net via optimiser.** Rip one net, re-route it at a high via cost (4.0), and keep the new route only if the
  net stays complete with fewer vias and is at most 10% (plus 2 mm) longer. It never loses a connection.
  lenice: −8% vias over the whole board.
- **Save the negotiated state** (lenice: `negotiated.json`, resumed with `--from-negotiated`). Negotiation is most of
  a full run's time (about 14 h on lenice). Every later step (last-mile settings, via optimiser, cleanup) can then
  be tried from the saved state in a few hours. Save the history cost of every grid point and the present-cost
  factor too, and have a way to continue negotiation from the saved state (lenice: `--continue-negotiation`). Then
  a run that hit its round cap can be resumed exactly, instead of restarting history from zero.
  Without the history, a resumed run doesn't reproduce a fresh one (lenice 5R8 review, 2026-12-15): plane repair's
  negotiation reads the history. Test that a resumed run gives byte-identical copper to an uninterrupted run.
  Every saved state and result file records where it came from: its source file and that file's hash, the
  settings that made it, and this run's settings. Never write over the input state. Type-check every settings
  file at startup, because a quoted number that crashes 20 h into a run costs the whole run.
  Also refuse, at startup, any option combination that would silently do nothing. lenice 5R8: a continue whose
  round limit is not above the rounds already done ran zero rounds, then spent hours in the later steps.
- **One last-mile pass does most of the work.** On lenice d36, pass 2 gained 4 connections for about 2 h.
- **A JSON command line and a result file.** Every router option comes in as a JSON `{setting: value}` file. Every
  run writes a result file holding the unrouted count, vias, DRC, trackgeom counts and a copper hash. That way
  runs can be compared and the record of runs is the progress log.
- **Floor check first:** route each failing net alone through everything else. If all of them route, the limit is
  congestion (fix with negotiation or placement), not blocked pins.
- Route each net at its class width. Never neck a track down below class width. If a neck is unavoidable, widen it
  back afterwards (ralice's `widen_thin`) and allow it in a named custom rule.
- Its routes are added as locked tracks and vias; the board's DRC then checks them.

---

## 5. Cleanup passes (order matters; check clearance before every change)

Each change is checked against other nets' tracks, vias, pads and NPTH holes, against keepouts and against the board
edge before it is applied. If every variant would break clearance, the item is kept and recorded as blocked.

1. **Micro segments** (under 10 um): delete them. At a free node, move the corner to where the neighbouring lines
   intersect. (`references/code/trackclean.py`)
2. **Collinear neighbours** at a free node: merge them into one segment.
3. **Jogs** (a +45/-45 pair with a middle under 0.5 mm): slide one outer segment sideways onto the other's line. The far
   corner slides along its neighbour's line, or moves within its own pad or via. (`references/code/trackclean.py`; 
   `references/code/dejog_webadf.py`)
4. **Hairpins**: straighten them the same way.
5. **Composite acute bends** (90 + 45 degrees within one track width): lengthen the middle segment so they become two
   separate bends.
6. **Anti-jag straightening** (`references/code/straighten.py`, from the owner's A600 hand edits):
   - Cut each trace into chains between fixed points: pads, vias and junctions of 3 or more pieces.
   - Along a chain, replace the **longest window first** with a straight line, or with a single bend if no straight
     line fits.
   - The replacement must stay within about 0.6 mm of the original (Hausdorff distance) and keep its clearance.
   - Of the two possible bend orders, keep the one nearer the original. That way a long 45-degree run is kept and
     extended.
   - A 45-degree line with a small sideways step in it becomes one straight line.
   - A chain that twists its way into a via becomes one long 45-degree run, extended until it lines up with the via,
     then one straight run in.
7. **90-degree corners** (from fan-out, pads or older copper): replace each with two 45-degree bends at least 0.5 mm apart (draw 0.502 mm; `references/code/dejog_webadf.py`), or the fix is itself a compact 90. If the chamfer does not fit, move the neighbouring copper or re-route the net; a 90-degree corner is never pinned or waived.
   **Compact 90s:** run `scripts/lengthen_corners.py`, which grows the middle segment to 0.502 mm along both outer legs. Redraw what
   it leaves: end the diagonal inside the pin's own pad, replace a zig-zag with one diagonal, or move the neighbour a little.
   Never pinned.
8. **Staircases** on critical and clock nets: straighten them. Failing that, re-route them with the A* router at a high
   bend cost, on the same layer first and then allowing layer changes.
9. **Dangling copper**: remove it only by KiCad connectivity (`BuildConnectivity`, `TestTrackEndpointDangling`), never
   by a hand-written endpoint test, which deletes T-junction copper. Undo the step if the unconnected count rises.
10. **Re-run.** Run DRC again after cleanup and refuse the result if it got worse. Run the cleanup twice: the second run
    must change nothing.

Report the segments and bends per net before and after cleanup.

---

## 6. Tests every routed board should have

- `test_fully_routed`: DRC reports 0 unconnected.
- `test_track_angles` (or the trackgeom equivalents): every count in section 1 is 0, apart from the pinned lists. It
  must **fail on an unrouted board**: assert that tracks exist, so the test can never pass on an empty board.
- Zero 90-degree corners and zero compact 90s, no pinned list for either. A pinned list of drifted turns, each checked to be 36-54 degrees and more than 0.5 mm from the next. A pinned list of staircases (non-critical nets only). For both lists, the test fails on a new item and on a pinned item that has gone.
- Connector and screw-hole clearance (`references/lessons.md`): accepted cases pinned with their gap. The test fails on a new part, a closer
  one and a pinned one that is gone.
- Class widths: each track is at least its class minimum. A track wider than its class appears only as a recorded
  exception.
- Power widths, and plane continuity (no plane island held by a single via).
- Reproducibility: the rebuilt board equals the committed board.
- Board tests may run on a board outside the repo through an environment variable, as lenice does with
  `AMIDOODLE_BOARD`.

---

## 7. Process rules

- **No Freerouting** on new work (owner, 2026-12-10: "it doesnt work well"). It stalled at 67-89% on lenice, left
  kinks, and is not exactly repeatable.
- The owner runs several projects' routing jobs at once. Only ever stop or count your own processes, identified by PID,
  process group or work directory. Never `pkill` by name.
- Run long jobs under `caffeinate -i` in their own process group. Cap them by work done (passes or reroutes), not by
  wall clock; a guard is only a safety net.
- Poll your own jobs to completion before you report. Never say a job is running without checking its process.
- Stopping rule for iterative rounds: stop after two rounds in a row that each clear less than 10% of what remains.
- Keep scratch boards outside the repo (for example `~/.cache/<project>/route/<run>/`). Commit only the finished board.
- Record every run as a row in the board's routing notes (change, result), and every rule decision with its reason.
- **Saving machine time** (a full run of a ~700-net 6-layer board took 33-36 h on a shared 10-CPU machine;
  owner, 2026-12-17: findings "especially things that can save time"):
  - Settle everything that changes routing order (new frozen stages, net classes, pair rules) before a full run.
    Run every rule test that will gate the board (pair skew, class reach to fine-pitch pins) on a window smoke
    first. lenice d41 spent 35 h and then failed the TMDS pair rule; a pair stage changes the routing order, so
    d41 could not be patched and d42 had to start fresh.
  - Rank placement changes with a window smoke (minutes to a few hours), never a full run: the smoke ranked the A2
    spread right (full runs later 37 vs 48) and rejected a spread at a cell of long pass-through airlines (+7 %
    vias, no gain), each saving a day and a half.
  - Watch a full run at equal rounds against the previous run, but don't trust an early lead: lenice d42 led d41
    at round 7 (317 vs 355 nets in conflict) and was level-to-worse by round 23 (232 vs 222). Early rounds only
    show a run that is clearly broken; stop one that is far worse at equal depth (as d38/d39 were), otherwise
    judge at the plateau.
  - Learn on a saved state (`--from-negotiated`, `--from-board --close`) rather than a fresh run: last-mile and
    clean-up experiments then cost hours, not days.
  - Only one long run of yours at a time on a shared machine; two at once slowed both.
  - Fold a task review's findings into the next task when it edits the same files; a separate fix round would
    collide with it, and the next task's review re-checks them.

---

## 8. Keeping this skill current

This is the one home of the standard. After every board, and whenever the owner rules on something:

1. A rule goes in section 1, in the owner's words with the date. Then check that sections 2, 5 and 6 and `check_board.py` say the
   same: a lesson added only to the lessons file left step 7 of section 5 telling people to make compact 90s.
2. A lesson goes in `references/lessons.md`, under its topic, with the board, the date and the number measured.
3. A tool that would help on another board goes in `scripts/`, with no project paths or names in it and a test in
   `test_tools.py`. Change a tool here first, then in the projects that copied it.
4. Run `python3 scripts/test_tools.py`, and `check_board.py` on one older board.
5. The skill is a git repo, shared with others. Pull before editing, read the file again just before changing it, and commit each
   change with its reason, then push (standing owner approval, 2026-12-13). `~/.claude/rules/pcb-routing.md` carries this rule
   to every project.
