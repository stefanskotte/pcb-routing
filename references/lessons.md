# PCB routing: lessons learned

By topic, with the board and date each came from. The rules are in ../SKILL.md; add to this file after every board.

### Placement and rules decide completion, not the router
- **Placement, not layer count, is the usual limit.** lenice: four to six layers took completion from about 51% to
  67%, but the unrouted connections stayed in the same areas (the CIA chips, U1500/USB, Zorro to CPU). Spreading the
  dense area and moving one part did more. ralice: rip-up cycling ended only when pinout and placement were planned
  together. When the leftovers cluster, fix the placement there before tuning the router.
- **Pick design rules from the fab's real capability at the start.** lenice: moving from 0.6/0.3 mm vias and 0.15 mm
  clearance to 0.45/0.2 mm vias and 0.1 mm clearance took completion from 75.6% to 88.6% in one run. A typical
  six-layer process allows 0.09 mm track/space and a 0.15 mm minimum drill; set annular ring, hole-to-hole and edge
  clearance to match the via, and check them in DRC. Keep the clearances that matter: clocks 0.3 mm, test pads 0.5 mm.
- **Stage order changes the result.** Frozen copper from early stages blocks later ones. Give the critical group its
  own first stage (ralice: CCK took a 57 mm detour when it shared a stage), and check its length gates after it. In
  lenice the power stage went from 28 to 2 failures between two runs of the new router.

- **Look at the whole board for empty space before tuning anything.** lenice (owner, 2026-12-11: "how come there are
  so few parts towards H3 and H4 ... you could probably save some vias and routing issues if you spaced it out a bit
  more"): the bottom 28 mm of the board was nearly empty while the CIA area was the worst congestion. No rule kept
  parts out. The placement data simply had no group centre below y 120 and fenced the CIA groups into the top 75 mm.
  Render the placed board (`kicad-cli pcb render`, and an SVG of the signal layers) and compare part density with
  where connections fail; check that group centres and regions cover the whole usable board.

- **Keep parts away from edge ports and screw holes** (owner, 2026-12-11: "I would appreciate components not being
  around the ports and screw holes on the edges"). Default figures until the owner says otherwise: no courtyard or via
  within 5 mm of a mounting hole's pad edge; nothing between an edge port and the board edge or between neighbouring
  ports; 3 mm clear round a port's courtyard on the board side, with the port's own ESD or filter parts as listed
  exceptions. Put this in the placer as a keepout and in a placement test, not only in a review.
  Two traps (lenice review): a via ban that limits the via *centre* to the ring lets its copper in by one via
  radius, so grow the ring by the via radius in one shared function that both the router and the checks use; and a
  port in a corner belongs to both edges (a port within 10 mm of a second edge), or the strip between it and the
  next port on that second edge is left unguarded.

- **Through-hole networks cost routing space on every layer.** A SIP resistor network blocks all signal layers and
  cuts both planes at every pin. lenice swapped 19 SIPs (about 140 pins) for 4-element isolated 0603 arrays, with the
  common side taken by one via to the plane it pulls to. A bussed SMD network (Bourns 4800P SOIC) is larger than the
  SIP and is the wrong swap.
- **Single-sided SMD assembly** (JLC) means all SMD parts on top. Decide this before placement: groups that prefer
  the back side, and decoupling under DIP sockets, need room on top.

- **Rank placements by a negotiated smoke test of the area, not by first-pass counts.** lenice: first passes differed
  by 1-6 of 648 connections between placements; four negotiation rounds separated them (93 against 82), and the full
  run agreed (118 against 74).
- **Put a fine-pitch IC between the two parts it talks to.** CIA-A's FPGA had both bus switches on one side, so 20
  nets crossed the near switch and 10 wrapped round the FPGA; moving it between them cut failures by a third.
- **A height keep-out bars only tall parts:** low parts can use the side that is empty under it (lenice's
  accelerator area: front empty, back full).
- **Measure part area per 10 mm cell** before blaming the router; on lenice 129 parts sat inside the later
  port/hole keep-outs, mostly in the strip under the rear connectors, which is also where routing failed most.

### Copper that must not move or vanish
- **Pours give way.** A fan-out pour stub was cut off by tracks routed after it (lenice). Make it fixed copper, or
  keep other nets out with keepouts.
- **Plane islands.** A 0.59 mm² sliver of the GND plane held by one via survived island removal, because the via
  touched it. A fan-out check that treats the zone as one item misses it; a test that counts plane pieces catches it.
- **Dangling-copper removal can delete connected copper.** A hand-written endpoint test removed copper at
  T-junctions; completion went backwards by 1-6 connections per round, unnoticed. Use KiCad's connectivity, and undo
  any cleanup step after which the unconnected count rises (lenice `guarded()`).
- **Fixed patterns stay fixed.** A vendor's layout (webadf: Raspberry Pi's core-regulator pattern) is checked by its
  own script (`verify_reg.py`, 0 differences) and excluded from cleanup; its off-45 copper is a listed leftover, but
  a 90-degree corner never is.
- **Pad-level clearance overrides** (0.5 mm test pads) and pad shapes (roundrect corners) must reach whatever does the
  routing; a router that squares off roundrect corners reports false violations.
- **A rule area that forbids nothing** (lenice's accelerator keep-out) must not become a routing obstacle.

### Tests that really test
- **A test must fail on an empty board.** lenice's angle test passed on the unrouted repository board, because no
  tracks means no faults. Assert that the thing measured exists.
- **Pinned lists must be two-way:** fail on a new item and on a pinned item that is gone, so the list cannot go stale.
- **Rebuild equals committed.** webadf rev D's build script rebuilds the board with 0 of 4081 items different;
  ralice's board is byte-identical every run. A cleanup run a second time must change nothing.
- **Compare a rebuild with what is committed, not with the working copy** (lenice 5R11, 2026-12-17). The
  regeneration test read every file under `hardware/`. It failed on the owner's open-in-KiCad state: `.history/`,
  `.DS_Store` and an edited `.kicad_pro`. Agents must not stage or revert those files. Read the tracked files from
  the index instead (`git ls-files`, `git show :path`).
  - A committed file that is truly stale (there, a `.kicad_pro` kept without the new sheet) is then an xfail whose
    reason states its exit condition, not a red test that hides others.
- **Class widths by script** (webadf `widths.py`): below-class only for named exceptions, above-class recorded.
- **Unit-test the geometry** (trackgeom cases: jogs, hairpins, T-junctions) separately from the slow board tests.
- **Test the rule the router enforces, not only trackgeom's list.** lenice review: two 45-degree turns the same way
  with a 0.2 mm leg (a "compact 90") gave all zeros in trackgeom; only the router's own search prevented it, so
  fan-out or cleanup could add one unseen. Check the minimum run between consecutive turns on the finished board.
- **A determinism test must cover the whole pipeline.** lenice first tested only the clock stage twice; negotiation,
  straightening and plane repair (most of the run) went untested. Use a small contested board that forces every
  stage, plus a hash of a full run compared once against a second run.
- **Clearance between two classes is the larger of the two, not the sum** (lenice added them: clock-to-clock 0.5 mm
  instead of 0.3). Use the same rule in the router and in the conflict check.
- **Byte-identical files need seeded UUIDs.** Two runs gave the same copper (same hash) but different .kicad_pcb
  files, because pcbnew gives every new track a random UUID. Seed KiCad's UUID generator in the routing script, and
  compare runs by a copper hash (`geom_report --hash`) as well as by file. Run the determinism check with different
  Python hash seeds, and sort anything that comes from KiCad's connectivity before it reaches the search.
  Never reuse the board builder's UUID seed for the router: lenice did, and new tracks drew UUIDs already on the
  board (3 in 2000), which UUID-keyed undo and pad checks can then lose. Use a separate seed or derive each UUID from
  the run input (lenice: a salted SHA-256 of the input file; pcbnew does not let Python set an item's UUID), refuse
  to save a board with a duplicate UUID, and test it. The bug was real: a re-run over a routed board left 127
  duplicated UUIDs.
- **Straighten after every stage that re-routes**, including plane repair; otherwise the repaired nets keep their
  staircases (lenice d23: 143, 127 after one more straightening pass).
- **Completion is chaotic under small rule changes.** lenice: correcting the class clearance to max() (which gives
  *more* room) took the result from 98 to 115 unconnected, because negotiation settled differently. Do not judge a
  rule change by one run; and once a best board was made by older code, record which code made it, since a
  "board equals a fresh run" test will fail on it.
- **Untracked files can break a regeneration test** (lenice: .DS_Store, .history, KiCad's .xdp in hardware/). Know
  which failures are those before calling a run red; do not delete the owner's files to make it pass.

- **Test pad shapes, not bounding boxes.** A 17.8 mm round battery pad's bounding box held another part's via; the
  fan-out took it as reaching the plane and left the pad off.
- **Every check at the end of a long pipeline needs a repair path and must save the board before it exits.** lenice
  plane repair handled islands and starved thermals but not a plane pad whose fan-out other vias had crowded out;
  the run stopped after 4.5 h with no board. Now a failed run saves `failed.kicad_pcb`.

### Speed
- Freerouting rounds took 45-60 min on a 170 x 170 mm six-layer board; the scripted router does a stage in seconds to
  minutes. Fast runs are worth more than a clever router: they allow many placement and cost experiments.
- Python A* is too slow for a whole large board; lenice moved the inner search loop to C (`tools/route_core.c`).
  Window every search; use numpy for the occupancy grids if the KiCad Python has it.
- Smoke-test on one net group or region before a whole-board run.
- lenice numbers: the C core does about 4 million expansions a second; a first pass over 1642 connections takes
  10-15 min; KiCad's Python has no numpy, and pure Python would be about 100 times slower.

- **Unbuffered logs.** A script that re-executes itself (route.py after writing net classes) drops interpreter flags
  such as `-u`; its log sat in an 8 KB buffer for hours and healthy runs looked stuck. Set `PYTHONUNBUFFERED=1`.
- **Stop long runs when their input changes;** a run on a superseded netlist is worth only its trend.
- **Process groups get reused.** A pid file from a finished run can name a group the OS has since given to something
  else (lenice: d25's group later belonged to macOS ReportCrash). Always check the group's command line points at
  our workdir before signalling it.

### The 45-degree-only router in practice (lenice, 2026-12-10)
- Copper from a direction-aware 45-degree search is clean by construction: trackgeom found 0 off-45, acute, kinks,
  hairpins and 90-degree bends on every board, and KiCad DRC found 0 clearance, edge and width errors. The drift
  fallback (36-54 degrees) was never needed.
- Things that still go wrong and need a test: the net's own vias (keep hole-to-hole from them and never add a via
  where one exists) and straightening that moves a segment a T joint sits on (leaves dangling stubs).
- Result (d21, reproducible from code in about 3.1 h): 94.0% (98 of 1642 left, on 61 nets) to the full standard
  (0 jogs too), KiCad DRC 0 errors, against Freerouting's 88.6% with 21 kinks. The leftovers sit where Freerouting's
  did (half in the CIA area; Zorro to CPU; round U1500): placement again.
- Watch the via count: a 1.5 mm-equivalent via cost gave 3545 vias against Freerouting's 1703. Tune the via cost
  before calling a board done.
- A broad plane-island repair (rip up every net near an island) can undo routing: d21 went from 85 to 98 unrouted.
  Keep the repair to the nets that actually touch the island.
- A C core needs a C compiler on the machine (system `cc`, loaded from KiCad's Python via ctypes); say so in the
  project's setup notes.

### Working with the owner
- Record each rule in the owner's words, with the date, in the board notes and here. The rules tighten over time
  (2026-12-10 on lenice: no Freerouting; no 90-degree corners at all; ±20% drift from 45 only as a last resort).
- When the owner points at another project for know-how, read it; that is where these rules came from (webadf,
  ralice, insanemembrane).
- KiCad 10 rewrites `.kicad_pro`, `.kicad_prl` and `.history/` on open: do not stage that churn with routing work;
  commit only the rule values a task changed.
- Report a partial board honestly: the best board's path outside the repo, what is left by area and net, and the
  remaining faults with coordinates, so the owner can finish or rule.

### Fresh placement with owner rules (lenice, 2026-12-12)
- To force an arrangement, fence each big chip in a band into its own sub-region. One region per FPGA and per
  bus switch keeps "FPGA between its switches" through legalising and annealing; a shared region lets the anneal
  stack them. Leave room for the escape rings: centre-to-centre spacing needs ring + courtyard + ring, or the
  middle chip falls out of its region.
- Parts with no scored nets sit on their group centre. Bulk caps on rail-only nets go wherever the centre points.
  Point such groups at space nobody else needs.
- A tall part with weak nets that nothing anchors can land anywhere legal. One part landed far from its chip and
  that group's wire grew 38%. Anchor big low-net parts after any keep-out change.
- A pin header's anchor is pin 1, not its centre. To push a header to an edge, fence the anchor to a strip as deep
  as the header's row pitch.
- Smoke-test both the area the parts moved to and the area they left. On lenice the old CIA strip went from 105
  failing to 0. The band they moved into failed 24 of 586, against 93 of 648 where the parts had been.
- Single-sided SMD: run a strict top-only rule that falls back to the back, to see what doesn't fit. At about 86%
  front courtyard use, the port corners and the corridor beside the CPU overflow first, and moving parts to the
  front there stopped that corridor converging. Treat decoupling under DIP rows on the back as its own cheap batch.
- The space between a DIP's pin rows on the back is prime room. On lenice, both PLCC flashes went there, under the
  bus pins.
- Run the determinism check several times on every variant, concurrently as the test does. One run in nine of
  one lenice variant swapped five identical caps.
- **Where placement nondeterminism came from (lenice):** part boxes were read from KiCad's courtyard polygons, and
  KiCad approximates arcs slightly differently from one process to the next. One arc courtyard (a battery holder)
  varied in about 2 of 150 runs. One cap then failed to find a spot, a retry widened a ring, and the whole board
  changed. The fix:
  - work out boxes from the courtyard shapes in whole nanometres, with arcs given a box that contains KiCad's;
  - sort parts, nets and pins by reference and pin, so a shuffled netlist gives the same board;
  - test both, and check the static set-up over a hundred or more runs; a rare glitch needs that many to show.
  - **KiCad's courtyard box lies the stroke less 5 um outside a straight outline's centre line** (0 for a stroke
    of 5 um or less), measured in KiCad 10 on rectangles and segments with strokes of 5-150 um. lenice first used
    "half the stroke + 20 um", which matches only the library's usual 0.05 mm stroke (45 um either way) and was
    20 um too big for a vendor footprint drawn at 0.01 mm (2026-12-16). Measure the rule over several strokes,
    not one, and keep a test that compares every footprint in the design with KiCad.
- Every placement variant needs a fan-out gate: the router's fan-out on each variant's board, 0 failures. On
  lenice a review fix round re-annealed one variant and broke fan-out without anyone noticing. The fix was a
  small via margin round two-pad SMD parts with a plane pad, and no plane-pad passive on the front over a large
  back-side part.
- Pack one side tight and fan-out can fail before routing starts: on lenice, variant B put a resistor's GND pad
  where no via fits. Make the placer check that each plane pin has room for a via, or run fan-out as part of the
  placement tests.
- A placement move that brings an IC and its decoupling caps over together can find no legal spot when that side
  is already full (0 of 771 tries on lenice). Check the acceptance rate before you count on such a move.
- After a determinism fix, the annealer visits parts in a different order and small parts move. One smoke test per
  variant then swings by ±50%, so rank variants on several runs or full runs, never on one smoke test.
- New parts added by a schematic script put their Value field on silkscreen. Check that before the renders reach
  the owner, or the boards look cluttered with part numbers.

- **Adding a block to a proven placement: place it locally, don't re-anneal (lenice 5R10, 2026-12-15).** A schematic
  change added 66 parts (an RP2350 video block). A whole-board re-anneal would have moved hundreds of parts that
  routing had proven. The placer gained a local mode: keep the base CSV, lift only the small parts centred in the
  block's window (40 of them), place the new parts, then put each lifted part back at the nearest legal spot (38
  moved, the farthest about 20 mm). It passed every placement, board and mechanical test (47) first time once these
  were fixed:
  - **Never lift an existing IC's decoupling caps.** A lifted +5V cap came back 8 mm from its RAM chip, because the
    new block had taken the room by its pin. Leave base decaps where they are and fit the block round them.
  - **Put a new IC's pin-side parts down before its decaps.** Series resistors and the regulator inductor came out
    8.5-13.5 mm from their pins when they went after the decaps. Placed right after the IC: 0.7-4.8 mm.
  - **Try the other side under the IC first for its decaps** (a QFN-80 on the back): five of its caps came within
    2 mm. The rest stayed at 2.6-7 mm, because the supply pins are spread all round the package.
  - **A new footprint under an old fixed reference** (USB-A to HDMI-A): at the old fixed spot it ran 2 mm off the
    board and into a fixed neighbour. Move the fixed spot within the old connector's span, and check the rear-panel
    test, the edge clearance of shield pads and the courtyard gap together.
  - Some placement targets in a brief can be impossible under the owner's keep-outs (ESD within 10 mm of a corner
    port: the nearest legal spot was 31-37 mm away). Log the conservative choice and its measured cost, and carry on.
    Read the owner's rule in full before accepting that cost. The lenice port keep-out allows a port's own ESD
    and filter parts as listed exceptions. The HDMI ESD clamp went on the back, 3.5 mm behind its socket instead of
    37 mm away, with a two-way test that pins it to that port's band (2026-12-15). An ESD clamp far from its
    connector protects little.

- **Check each clock net's class against the pitch of the pins it lands on (lenice 5R10, 2026-12-16).** A new
  clock net (7 MHz into an RP2350's XIN on a 0.4 mm-pitch QFN-80) went into the board's Clock class (0.2 mm track,
  0.3 mm clearance). No track of that class fits between pins 0.4 mm apart, so the frozen clock stage left it
  unrouted, and it would have stayed so after a day's run. A second class for clocks on fine-pitch pins (signal
  width and clearance, still routed first, frozen, 1 mm between turns) routed it at 29.4 mm with 3 vias. Route the
  clock stage on its own on every new placement (seconds) before starting a full run.

### Place a cable connector by where its cable goes (ralice drop-in board, 2026-12-23)

- A plug-in board had its harness header on the edge that was free, not on the edge facing the header it cables to. In the
  machine the straight line was about 220 mm; the design had assumed 150 mm or less. Owner: "it would have been smarter
  to have that closer to the ram".
- Before placement is frozen, overlay the board on the host board's layout in its real orientation, measure every cable from
  pin 1 to pin 1, add slack for the bend, and compare it with the length the signal budget assumes. Test that number.

### Finding a spot for one tall part in a proven placement (lenice 5R11, 2026-12-17)
- A 16 mm header (J1502, USB 2 x 5) had to go "near the USB block, cable to the I/O shield". It may not stand in
  the accelerator keep-out (10 mm height) or under a Zorro card (7.5 mm). That leaves only edge strips.
- The method: lift the part, then test every spot of a 0.5 mm grid in the strips, in all rotations, with the
  placer's own legality test. Drop the spots inside an owner keep-out (port bands, hole rings). Then sort what is
  left by what blocks it: small liftable parts, or ICs, fixed and annealed connectors.
- On lenice: 9710 spots clear of the owner keep-outs, 63 legal, all on the front edge. Every spot nearer the
  USB block needed an IC (Paula DIP-48, an LF347, the USB IC) or another header moved. The part stayed on the front
  edge, with its cable path measured (about 187 mm round the keep-out) and recorded as a waiver.
- Set "near" targets for tall parts from this scan, not from a guess: the target that 5R10 gave was blocked by a
  22-pin socket.

### Schematic changes ahead of a re-layout (lenice, 2026-12-12)
- KiCad treats a reference ending in a letter (RN100A) as unannotated and warns on every netlist export. Name
  split parts RN100-1, RN100-2, or with a digit suffix.
- Any build script that deletes and regenerates its output folder must never point at a folder holding the
  owner's uncommitted files. Build into scratch and copy the changed files over. A board builder that rewrites the
  project's design rules whenever its output path equals the project board will churn `.kicad_pro`. Pass it an
  equivalent path that doesn't compare equal, or better, fix the comparison.
- Before deleting a part that hangs off a bus, remove its bus entries and their labels too. Pruning leaves
  label-on-entry stubs that still look like bus taps. A global label placed where the sheet already names the
  net locally raises `same_local_global_label`, so use the label kind the sheet already uses.
- Free-room search on a crowded sheet: measure labels by their displayed text (strip `~{...}`) and give each new
  part its own box. If nothing fits, grow the paper size; existing coordinates stay where they are.
- The placer's height table has to tell a socket from a soldered part of the same package. A PLCC socket is about
  9 mm; a soldered PLCC is about 4 mm. A wrong height bars low parts from height-limited keep-outs.
- Turning a SIP or THT network into SMD arrays: check whether each network is bussed or isolated, and which pin
  is common, in the schematic. Then prove it with a netlist test that maps each old pin to its new part and pin
  and compares every net's members before and after.
- Jumper selects: put the common net on the middle pin of a 1xN header. An option that ties a driven signal
  (a CPU line) to the selected net gets its own header and a series resistor. On a 2xN header with several
  sources in one row, a jumper fitted along the row shorts them. Add a test that every adjacent pin pair has the
  selected net on one side.
- Amiga: Gary's `_ROMEN` is asserted on reads only (PRW=1). A ROM you can write in place needs its own address
  decode for /WE.
- Use long routing waits (lenice, 2026-12-14: about 10 h left on three full runs). Schematic-only work that
  touches different files than the routing (new sheet, its tests, the BOM, the design doc) can go ahead in a
  separate git worktree, so neither job's files collide. Leave the board and placement files alone there; that
  block gets placed and routed later as a local re-place and area re-route. Make the fab outputs (gerbers,
  drill, position, final DRC and silkscreen) only after the last schematic change has been placed and routed,
  or they get thrown away.
  Caveat (lenice, 2026-12-15): merging the schematic change while routing runs are still going means none of
  those runs matches the netlist at HEAD any more, so none can be committed. Either merge it only after the routed
  board is committed, or plan for it: place only the new block onto the proven placement (a local placement mode
  that keeps every existing part and moves only what the block displaces, never a whole-board re-anneal), then do
  one fresh full run at HEAD. Before you approve a run, check that its netlist matches HEAD.
- A schematic-only task that adds parts, or swaps a part under an existing ref, turns the board parity and
  placement tests red until the re-place (lenice 5R9, 2026-12-14: 17 tests). Hand those tests over as the layout
  task's to-do list; don't touch the board in the schematic task.
- kicad-cli runs leave `~<project>.kicad_pro.lck` lock files, and `git add hardware/` committed one. Ignore `*.lck`
  everywhere, not only `*.kicad_sch.lck`.
- Generating a new sheet: a free-room scan per part is quadratic. A column packer placed about 70 symbols
  instantly. Take each stub's direction from the library pin's angle, not from its x offset, and tie stacked pins
  only once.
- Before you wire an external clock to an MCU's "clock input" GPIO, check the MCU's PLL reference path. On the
  RP2350 only XIN feeds the PLLs (datasheet 8.6.1); a GPIN pin can't. lenice ended up with a 0R choice of 7M or
  the 12 MHz crystal on XIN.
- A new symbol in a shared .kicad_sym breaks tests that regex the whole file for one symbol's pins. Parse the one
  symbol by name.
- A polarity-sensitive SMPS inductor needs a polarity-marked footprint and the reference design's pin order. The
  RP2350 core regulator is one (datasheet 6.3.8.3); a generic L land pattern loses both (lenice 5R9 review,
  2026-12-14). Copy the reference's footprint and test that pad 1 sits on the right net.
- A 2x5 USB header for a standard front-panel cable must not have a pin 9 (the key). A full 2x5 header stops
  the cable seating. Use a footprint without pad 9 and a keyed part, and test that the pad is absent.
- Adding a sheet also adds an entry to the `sheets` list in `.kicad_pro`. That list is a cache KiCad rewrites on
  save. If the owner has uncommitted edits in `.kicad_pro`, leave that entry out of the commit (lenice 5R9,
  2026-12-14): the merge then goes through without touching their file, and KiCad adds the entry back when they
  next save.
  - Better, once the owner agrees to a commit (lenice 5R11, 2026-12-17): commit exactly the generator's output
    through the index, leaving their working copy alone: `git hash-object -w <regenerated file>`, then
    `git update-index --cacheinfo 100644,<blob>,<path>`, then commit. Their file there held a KiCad 10 settings
    upgrade and no new sheet, so committing it as it was would still have failed the regeneration test; the
    index route made the test pass in one step with no xfail.
- Agents in a worktree sandbox could not write to the main checkout or run git outside the worktree. Have them
  write the report inside the worktree, then copy it across and lift their lessons into the skill yourself.

---

### Bringing a finished board up to the standard (webadf rev E, 2026-12-12)

Rev E was routed by hand to the older rules and passed every check it had. Measured against section 1 it had 41 compact
90s and 4 staircases, one of them on SWCLK. All are gone, with 0 DRC errors; three things moved, by 0.03 to 0.4 mm.

- **A 0.3 mm grid chamfer is a compact 90.** Its leg is 0.424 mm, under the 0.5 mm limit, and it is what hand routing on a
  0.3 mm step leaves at every corner. Draw corners with a leg of at least 0.36 mm in x and y (0.51 mm long).
- **Old checkers pass them.** trackgeom has no compact-90 count and takes a 90-degree bend as clean. rev E's `check45.py` let
  a same-way chamfer through as a mitre. When this standard tightens, re-measure boards that already pass.
- **Lengthen first, redraw second.** Growing the chamfer to 0.502 mm along both outer legs, each leg kept on its own line,
  cleared 32 of 41. Use 0.502, not 0.500, so rounding cannot drop it under the limit. Run DRC after it: a longer chamfer cuts
  the corner and can meet a pad there.
- **What fixed the other nine:**
  - end the diagonal inside the pin's own pad, so the second turn is a pad joint (QFN and USB-C pins);
  - replace a zig-zag with one long diagonal (this also clears most staircases);
  - start a vertical run 0.06 mm off the pad's centre line, still in the pad, when that lets it pass a via straight;
  - move the neighbour a little: a resistor 0.1 mm, a via 0.03 mm, another net's exit from its pad 0.4 mm.
- **A moved via must clear every layer.** One moved for room on F.Cu landed 0.075 mm from a B.Cu track.
- **Make it a build step.** Put the fixes in the build as a last step that matches the old runs by coordinates and stops,
  without saving, if one is not there. A second run must change nothing.
- **Build scripts must not hold absolute paths.** A rebuild in a scratch copy wrote over the board in the real worktree, since
  a helper's default path and a `sys.path` line named it. Derive paths from the script's own folder, and compare the hash of
  the real board before and after a scratch rebuild.
- **Gitignored build scripts cannot back a rebuild test.** rev E's are in `.bench/`, so "rebuild equals committed" was run by
  hand (1498 of 1498 tracks, vias and parts the same), not by CI.
- **Connector spacing on a board placed before the rule.** 34 parts sat within 3 mm of five connectors. The owner accepted
  them as they are. They are pinned with their gaps in a JSON file; the check fails on a new part, on one that comes closer and
  on a pinned one that is gone. Use the 3 mm rule at placement; do not re-place a finished board for it without asking.
- **Count terminals the same way everywhere.** Two correct-looking checkers differed by one compact 90 and one jog, because one
  took a joint inside a via's ring, off its centre, as a free node. A joint in a via's copper is a via joint.
- **A line that must cross round a neighbour's via is a staircase by default** (webadf lwb-adapter, 2026-12-15). GPIO0 left
  its via and went round WL_ON's via 1 mm west: NW, W 0.58 mm, SW 0.71 mm, S, a staircase. Its own `check45.py` passed it
  (it allows 90-degree bends and has no staircase count). Size the detour from the clearance: the lift over the via is via
  radius + half track + clearance (0.25 + 0.075 + 0.15 = 0.475 mm; 0.5 used); then make the run beside the via at least
  1 mm and the last diagonal at least 0.5 mm. That ended the staircase (1 -> 0), with DRC 0, pins 98/98.

### Making the tools work on any board (2026-12-13)

- **A text pattern for tracks can miss tracks without a word.** KiCad puts `(locked yes)` between a track's width and layer, so
  rev E's checker, written on unlocked boards, would have skipped ralice's locked tracks and passed. Parse the
  s-expressions, and compare the number of tracks read with the number in the file.
- **Check a pad reader against KiCad on several projects.** Chamfered pads (insanemembrane) were read as rounded, which moved its
  counts by a few. After the fix, ends within about 1 um of a pad's edge are the only known difference.
- **File order is random.** KiCad saves new tracks by their random UUIDs. A cleanup that walked chains in file order gave a
  corner 0.4 um off in some rebuilds and not in others. Sort by net, layer and position first, and rebuild at least
  five times before calling a build repeatable: the first two runs agreed.
- **`.gitignore` can hide a build folder.** webadf ignores `build/`, so `git add` of a folder by that name does nothing
  useful. After adding new files, check that they are in the commit.
- **Check a board's text in a rebuild too.** Copper and placement matched while the title on the board was the wrong revision.
- **Lengthening corners suits an open board, not a dense one.** `lengthen_corners.py` fixed 33 of 41 on webadf rev E, but 12 of about
  140 on ralice's dropin: there the corners sit in tight buses with no room, and only a re-route to the rule will fix them.
- **How older boards stand (2026-12-13, no exceptions applied):** ralice interposer 45 single 90s, 55 compact 90s, 455 jogs,
  148 staircases; ralice dropin 4, 139, 164, 92; ralice carrier 23, 0, 1, 2; webadf rev D 0, 34, 0 outside the regulator, 5.
  They were accepted to earlier rules. Ask the owner before re-routing one.

### Watching long runs (lenice, 2026-12-13)
- Wait on a job that exits when the runs finish (an `until` loop on the run's exit marker), not on a watcher
  with a time limit. On lenice a 30-minute watcher expired before the smoke runs it watched had finished, and
  the results then sat unread for several hours (2026-12-13).
- Every long phase logs a progress line at least every few minutes, with the elapsed time: each negotiation
  round, each N nets of a via optimiser, each last-mile try. On lenice, a via-optimiser smoke run wrote nothing
  for over 30 minutes, so nobody could tell whether it was still working.
- To prove a run is alive, check that its CPU time is still climbing and that its log is still being written. A
  live process alone proves nothing.
- Size the number of concurrent runs to the free cores, not to the total. The owner runs other projects on the
  same machine. On lenice, 9 runs on 10 cores with a load average of 16-27 got about 55% of a core each.
- In a headless pcbnew log, KiCad's line `assert "traits" failed in Get(): create wxApp` is harmless.
- A subagent that is "waiting on background work" can end its turn and never come back. On lenice, the routing
  implementer went idle at about 02:00, after its last smoke run. It never started the planned full run, never
  wrote a report, and the controller only noticed 10 hours later. When the controller wakes, it checks: does each
  implementer still exist (ListAgents), is the run log still being written, and has the progress log gained a line.
  If an implementer has gone quiet, resume it with a concrete next step. Never just wait.
- Don't run smoke tests alongside a full run's early negotiation rounds unless the free cores cover both. On
  lenice, four smokes next to the full run stretched negotiation round 0 from about 25 minutes to 56.
- Tell the implementer to clear any new placement variant with the controller before routing it. Unplanned
  variant runs compete with the main run for the cores.

### Negotiation and leftovers (lenice part 8, 2026-12-13)
- **Present-cost cap.** If PathFinder's present-congestion factor (`pres`) is capped too low, negotiation
  plateaus: the conflicts stop falling while the unrouted count stays small.
  - On lenice, with pres capped at 3.0 and growing ×1.5 per round, conflicts stopped falling from round 13
    (220-225 nets in conflict) through round 20, at 6 unrouted.
  - Raising the cap barely helped. A re-run with a cap of 6.0 and growth ×1.25 tracked the old run round for
    round: 241 against 243 conflicts at round 11, and 209 against 222 at round 20. It ended at 191 after 25 rounds
    (about 13.5 hours).
  - It also settled worse: 176 connections failing at the settle, against 85 on an earlier lenice placement with
    the lower cap.
  - So a flat conflict count is a sign of over-capacity, not of a low cap. Don't buy more rounds or a higher cap.
    Find where the conflicting nets sit and fix the placement there, or hand the leftovers to last-mile rip-up.
- **Full-board result with last-mile rip-up (lenice d36, 2026-12-14).** On a 1681-connection six-layer board,
  last-mile is what turned a stuck negotiation into a near-complete board:

  | Phase | Failing | Tries kept | Time |
  |---|---|---|---|
  | after negotiation | 176 | | |
  | last-mile | 58 | 53 of 238 | 3.4 h |
  | via optimiser | | | 0.4 h; vias 4007 → 3683 (−8%), no connection lost |
  | repair last-mile, after plane repair | 48 | 49 of 219 | 2.7 h |

  The total was 21.6 h, with DRC at 0 errors and trackgeom at 0 apart from staircases.
  - Budget for last-mile: it costs as much wall time as the whole of negotiation's tail.
  - Rounds 13-24 of negotiation bought fewer conflicts than one hour of last-mile did. Cap negotiation at the
    plateau (three flat rounds) and move on to last-mile.
- **Map the leftovers, then spread locally.** Bin a full run's unrouted connections on a 10 mm grid.
  - On lenice d36, 12 of 48 sat in two cells: a data bus between back-side transceivers, a flash and a buffer, with
    their decaps beside them, all on B.Cu.
  - A local spread of that cluster (variant A2: escape rings of 2 mm round the two transceivers and 1.5 mm round
    the flashes and the buffer, nothing else changed) took the area's smoke test from 6 failing to 1, with vias +0.8%.
  - A local spread is cheap and keeps the rest of the board's results. Prefer it to a whole-board re-place.
  - The full run confirmed it (lenice d40 against d36, same router settings): 37 against 48 unrouted, vias +1.6%.
    The smoke test of the cluster's area ranked it right.
- **A cell full of midpoints is not always a crowded spot (lenice 5R11, 2026-12-17).** d41 left 15 of 48 in the
  30 mm cell x 90-120, y 90-120. Their median airline was 70 mm: long connections whose midpoints only fall there.
  - Escape rings round the parts there with leftover pins (variant A2HS: the CPU socket 1 mm, a TSSOP 0.3 mm) moved
    8 small parts.
  - The window smoke with d37's settings gave 0 failing for both A2H and A2HS, but A2HS had 7 % more vias (452 against
    422) and more nets still in conflict after negotiation (13 against 3). Not kept.
  - A window smoke routes only the nets with a pad inside, so it cannot load traffic that passes through.
  - Check the airline lengths first: `scripts/leftover_grid.py` prints each cell's median airline and marks a cell
    "passing through" when it is over three cells long.
  - Rings round a socket's neighbours can also take the pads of a DIP socket next to them. The placer then finds no
    legal spot for that socket: U899 with any ring on U105, U507 or U509.
- **Last-mile rip-up plus the per-net via optimiser** was the best combination in smoke tests. The two are
  complementary: last-mile clears the leftovers, and the via optimiser then removes 10-15% of vias without losing
  a connection.

  | Area | Unrouted before | Unrouted after | Vias before → after |
  |---|---|---|---|
  | lenice corridor | 38 | 4 | 1213 → 1031 |
  | lenice bottom band | 23 | 9 | 1192 → 1054 |

  Negotiation memory, detour-friendliness and the layer-direction cost each did little or harm (failing count):

  | Option | Bottom band (base 23) | Corridor (base 38) |
  |---|---|---|
  | detour-scaled rip cost | 32 | 33 |
  | pairwise rip-up memory | 26 | 35 |
  | layer-direction cost 0.5 | 76 | 35 |

  The layer-direction cost hurt the power nets. Drop all three.
- **With last-mile rip-up on, a higher via cost no longer costs completion (lenice d37, 2026-12-15).** Same
  board and settings as d36 (via cost 1.5 mm: 48 unrouted, 4244 vias), via cost 2.25 mm: **46 unrouted, 3711 vias
  (-12.6%)**, DRC 0 errors. Negotiation settled to 160 failing (d36 176) and last-mile cleared it to 46. Before
  last-mile existed, via cost 3.0 cost a few percent of completion (part 5); re-measure the via cost whenever the
  router gains a finishing step.
- **What top-side assembly costs.** Moving all resistors to the top raised the corridor's unrouted count from 4 to
  10. Also moving the non-decoupling capacitors gave 7 unrouted and about 6% more vias, with about half as many
  parts on the back (458 → 245). Measure each top-side batch with the same smoke test before committing to it.

### Differential pairs with a sequential 45-degree A* (lenice 5R11, 2026-12-17)
Rule to meet: each TMDS pair's two lines on the same layers, the same via count, at most 5 mm skew (four pairs,
about 80 mm each, from an HDMI-A receptacle's 0.5 mm-pitch single pin row, with its ESD part under it on the
back, to series resistors by the source). No coupled search; a stage of its own right after the clocks, frozen.
- **The attraction:** a cost on every grid point the partner's routed copper is not next to (a penalty, since A*
  needs no negative costs; 1.0 extra per mm). On a toy board the second line ran beside the first for 97 % of its
  length. On the real board that search often hit its expansion cap, so a plain route must stand behind it.
- **Do not raise the heuristic weight to cure the cap.** At weight x2 every pair reached, but the second line
  ran its own way (0-20 % beside the first).
- **The first line walls in the second's pin.** Routed whole, the first line's link from its pin to the ESD pad
  crossed just over the partner's pin (0.5 mm pitch, one row), and the partner could no longer leave it. A
  history-cost guard round the partner's pads did not help: at 0.4 mm it was crossed just outside; at 1.3 mm the
  first line's own exit through the guard blew its search cap. What helped: route both lines' short links (pin
  to ESD pad) before either long run.
- **No one recipe fits every pair.** Eight tries a pair (which line first; short links first or the line whole
  with a greedier second search; the second line's via cost 6 or 30), each lengthened if only the skew is over,
  and the best kept. Then the stage again in another pair order if a pair still misses: in order CK, D0, D1, D2 one
  pair was a via off; with D0 first all four met the rule. Skews 0.7-2.0 mm, 382 s for the stage.
- **Skew by 45-degree bumps:** out 45, up, 45 along, back, on the short line's longest straight segment, each
  checked for clearance; tops, sides and the runs either side at least 1.02 mm so no staircase forms. Up to 13 mm
  added on one line.
- **A 1 mm minimum run between turns on the pair lines** (as on the clocks) did better than 0.51 mm (1 pair off
  the rule against 3), and needs no straighten of the second line, which would pull it off the first.
- **Routing everything's short links first, stage-wide, was worse:** the connector area filled up and one line
  could not route at all.
- **Full-board result:** routed in its own frozen stage after the clocks, the four pairs went from up to 15.9 mm
  skew (d41, routed with everything else) to 0.7-2.0 mm, and the board was no more congested for it: 317 nets in
  conflict at negotiation round 7 against 355 without the stage (d42 vs d41, same settings); by round 23 the two
  were level (232 vs 222), so the stage costs about nothing in congestion.

### Closing the last connections: regional negotiation does not work (lenice 5R11, 2026-12-18)
Owner, 2026-12-18: the router itself must close the board ("make this skill do it - even if it took many hours").
- **Regional negotiation failed twice on d41's 48 leftovers.** It ripped the nets round an open connection and
  negotiated them again, kept only on a gain.
  - Ripping every net in a 3 mm box round A20's open airline (70 nets), then 10 rounds: 3.6 h, 48 -> 150 open,
    undone.
  - Negotiating only the 12 open nets grouped in that box: 3.3 h, 48 -> 141, undone.
  - The other boxes held 133-580 nets: the open airlines are long.
- **Why (one round, 4 min of negotiation, measured):** at the first round's cheap rip cost (0.6 per point) the 12
  open nets tunnel through 84 other nets. Few rounds cannot clear that much conflict. The settle step then rips the
  later net of each conflict, and its clean re-route fails: 27 nets newly open, 11 with no copper at all. The opens
  are real failures, not conflicts counted as open. On a congested board, regional negotiation is the global
  problem again.
- **The safe shape is last-mile's:** an expensive crossing (rip cost 3.0), a cap on the nets ripped (16), and a try
  kept only if the open count falls. Escalate that shape (bigger boxes, blocker chains, several open nets in one
  try) rather than negotiating.
- **Find the cause on one try with one round before a second long run:** a 30-minute replay with per-net output
  showed what two runs of 3-4 h did not.

### Closing the last connections: raise the search caps first (lenice 5R11, 2026-12-18)
- **Many leftovers are search-limited, not blocked.** d41 left 48 open after its own last-mile. On four of its
  nets the last-mile "crossed" try was rerun with larger expansion caps: rip-search windows 5/15/40 mm at
  4M/16M/100M (default 2M/8M/20M), and a clean 60 mm window at 100M.
  - Three of the four closed: _INDEX 3 -> 0 and XRDY 3 -> 0 with no other net ripped, _STEP 3 -> 0 with 2 ripped.
  - 48 -> 39 open in 50 min, DRC 0 errors.
  - The same nets with default caps but bigger boxes, group tries and blocker chains: one closed in 1.8 h.
- Long airlines (median about 60 mm here) need searches that the default caps cut off. Raise the caps before
  ripping more copper. Caps are parameters (`RIP_WINDOWS`, `LAST_MILE_WINDOWS`), so this is board tuning, not new
  code.
- Use `CLOSE_ONLY` (named nets) to try settings on a few leftovers in under an hour before a whole-board pass.

### Closing the last connections: cheap tries on every net before dear tries on any (lenice 5R11, 2026-12-18)
- **Order the escalation by try, not by net.** The first whole-board close on d42 (50 open) gave each net its full
  ladder before moving on. Its first net (an HSTX stub) failed every rung, and each was undone:
  - crossed try at 1x, 5x and 25x caps, 1 -> 2 open each;
  - 1 mm box rip (18 nets), 1 -> 5 in 53 min;
  - 3 mm box rip (32 nets), 1 -> 13 in 2.1 h.
  - After 8 h no other net had had even the cheap crossed try that closed 3 of 4 nets in the smoke above.
- Run each tier across all open nets before the next, dearer tier (lenice `LAST_MILE_TIERED`). Big box rips come
  last, so one hard net can no longer use up the night.
- Big box rips on a dense board mostly make things worse (1 -> 5, 1 -> 13 above). Keep them as the last tier, with
  the keep-only-gains gate.
- **Measured with tiering on (d42-close2, 50 open at start):**
  - crossed try at 1x caps: 7 kept in about 10 h;
  - at 5x: 2 kept (BFC0, _RDY);
  - at 25x: 0 kept in about 9 h, every try worse and undone (e.g. 1 -> 4, 1 -> 2).
  - On this board, scaling past 5x buys nothing; use caps of (1, 5) and save the time for the next tier.
  - Then the 1 mm box tier: 25-33 nets ripped a try, about 1 h each, every try worse and undone (ICE6 4 -> 16,
    HDMI_G1 1 -> 12). With blocker chains on (depth 2), a box rip cascades.
  - Total: 9 tries kept, about 50 -> 35 open, all in the first 16 h; nothing in the next 24 h. Stopped at 40 h.
- **A close run that saves its board only at the end loses its gains when stopped.** A deterministic replay brings
  them back (same order, same results), but it costs the hours again. Either checkpoint the board after each gain,
  or drop the tiers that measure no gain before the run.
  - lenice now does the first: `--close` writes `checkpoint.kicad_pcb` (temporary file, then rename) after every
    kept gain, and a stopped run resumes with `--from-board --close` on it.
  - d42-close3 ran without it (it started before the checkpoint code) and its 24 gains were lost when the owner
    stopped routing. Never start a long close run on code that cannot checkpoint.
- **Crossed tries only, at 1x and 5x caps, tiered, depth 2 (d42-close3, 50 open at start):**
  - pass 1: 11 kept in 25.5 h, 50 -> 38;
  - pass 2: 10 kept in another 17 h, 38 -> 26;
  - pass 3: nothing more in the 1.2 h before it was stopped.
  - The gains grow slowly but steadily while a pass still keeps tries. Each pass costs the same time whatever it
    gains, so watch the gains per hour, not the count.

### Diagnose each leftover before choosing the next method (lenice 5R11, 2026-12-21)
Tool: `references/code/diagnose_leftovers_lenice.py` with `diagnose_open` in `grid_route_lenice.py`. For each open
connection it reports two things.
- **Pin escape:** can a track get 2 mm out from each end's pad? It checks with the routed copper in place, and
  again with other nets' routed copper ignored.
- **The corridor:** the cheapest route with other nets' routed copper almost free (0.01 a point). It reports the
  route's length, layers and vias, and which nets, on which layers, lie on it.

Classes:
- pin-escape or corridor: routed copper blocks it, so it is the router's job;
- "(fixed)": pads, fan-out or frozen nets block it, so it needs a placement change.

On d42 (50 open on 37 nets), the run took about 25 min:
- 17 corridor;
- 15 pin-escape (routed copper rings the pad);
- 1 pin-escape (fixed): /CIA-B/ICE6. No corridor exists even with all routed copper ignored, so it is the
  placement-change case.
- 4 now route clean as they are, a plain re-route: A5, D10, A10, _INT6. Other nets moved since they failed.
- The short ones are a few nets on one layer, the candidates for layer swap or shove. Examples:
  - HSTX_D0_N: 3.6 mm, 4 blockers;
  - HDMI_G1, G2 and R1: 7-9 mm, 7-8 blockers on B.Cu;
  - RN908_P3: 6.4 mm, 6 blockers.
- The long corridors cross the board (100-210 mm) through 35-88 nets: congestion, not one bad spot.
- Run the diagnosis before building a method, so the method is picked from the table.
- **Moving the corridor's nets off it ("reserve" try, a layer swap or shove by re-routing) closed 0 of 6** short
  leftovers on d42 in 76 min. It moved 4-8 nets each; the counts went 1 -> 1, 2 -> 3, 1 -> 6, 1 -> 5, 1 -> 6 and
  1 -> 2, all undone. The moved nets found no other room. A few blockers on one layer does not mean room elsewhere:
  round a fine-pitch QFN the other layers are full too. Check free capacity on the other layers before building a
  move-the-blockers method.

### Part nudges on a routed board: move only the part and its own fan-out (lenice 5R11, 2026-12-22)
A part nudge moves a small passive or decap by 0.25-1 mm within every placement rule, then re-routes what the move
disturbs. It is kept only if DRC's open count falls with no error. The nudges are committed placement input
(a variant's `nudges`), so the board can be rebuilt.
- **Keep the routed board and move only the part, with its own fan-out** (the locked stubs that start in its pads,
  and the vias at their ends). Then re-route only the nets the move disturbs: the part's own nets, and any net whose
  tracks or vias no longer clear the moved copper.
- **Two ways that failed, both measured:**
  - Re-routing every net within 4 mm of the part ripped 116 nets a try round a QFN: 2 tries in 6.5 h, both worse.
  - Rebuilding the board from the nudged placement re-made the fan-out of the whole board slightly differently,
    and the first try ripped 514 nets.
- **Watch the first try's rip count.** It should be a handful of nets. Hundreds means the try is not local: stop
  and fix the method before spending hours on it.
- Not measured to the end on lenice. The owner stopped routing for a layout redesign before the first sound smoke
  finished.

### When to stop closing and go back to placement (lenice 5R11, 2026-12-22)
Owner, 2026-12-22: stop routing and redesign the layout. These measured signals say the router has reached
saturation and the placement is the limit:
- **The tiers have stopped gaining:**
  - d42-close2: nothing in 24 h after its first 16 h;
  - the 25x cap tier gained nothing in 9 h;
  - every box rip was worse;
  - a close pass that keeps no try.
  - Stop after one full pass without a kept try, or when a tier has gained nothing for as long as the cheap tiers
    took.
- **The diagnosis classes show placement problems** (`diagnose_leftovers` on d42, 50 open on 37 nets):
  - a pin-escape blocked by fixed copper (ICE6): it cannot route whatever the router does;
  - pin-escapes and short corridors in one cluster whose every layer is full (the RP2350 QFN and HDMI parts: 7-9
    mm corridors, 7-8 blocking nets on B.Cu). Moving the blockers off the corridor closed 0 of 6;
  - long corridors (67-210 mm) through 27-88 nets each: congestion across the board, not one bad spot.
- When most leftovers are dense clusters plus fixed blocks, closing methods only trade one open connection for
  another. Change the placement and route again.

### Placement for a router that must close the board itself (lenice 5R11 diagnosis, for the redesign, 2026-12-22)
What the leftover diagnosis says a dense board's placement must give the router:
- **Escape room round fine-pitch QFNs.** On lenice the RP2350 (QFN, 0.4 mm pitch), its decaps, the HSTX resistors
  and the HDMI glue parts were packed so tightly that every layer was full within a few mm of the pins:
  - 15 of 37 open nets were pin-escapes;
  - the HDMI cluster's corridors were 7-9 mm long with 7-8 nets on them.
  - Keep a ring free of other parts and vias round such a QFN, wide enough for one via per signal pin. Put its
    passives just outside that ring, not packed against the pins.
- **Corridor capacity for the long bus nets.** 17 leftovers were long corridors across the board (address, data
  and control lines between the CPU, RAM, CIA and floppy parts). Their routes crossed 27-88 other nets.
  - Place the bus ends so the buses run in parallel bands with free inner-layer width.
  - Check a placement with a window smoke and `leftover_grid` (median airline) before a full run.
- **No pin boxed in by fixed copper:** ICE6's pad had no way out even with every routed net removed. Run
  `diagnose_leftovers`, or an escape check on the unrouted board, to catch these before routing.

### Ideas from Freerouting's source worth porting (research 2026-12-12; full notes in lenice freerouting-research.md)
- **Last-mile rip-up** (`LastMileBlockerRipup`, `RetryNeighbourhood`, `BoardHistory`). When the leftovers each
  route on their own, rip the other nets' copper in a box around one failed connection. Route the failed one
  first, re-route the ripped nets, and keep the result only if the unrouted count falls.
- **Via optimiser** (`BatchOptimizer.optRouteItemOnBoard`). Take one net at a time: rip it, re-route it at a high
  via cost, and keep the new route only if the net stays complete with fewer vias. Unlike a global via-cost run,
  it can't lose connections. Freerouting's low via count comes from shoving, pull-tight and this optimiser, not
  from a higher via price (about 1.1 mm for SMD-only nets).
- **Negotiation memory** (`MazeRipupResolver`, `RipupMemory`). Make nets that already detour cheaper to push
  through, and stop pairs of nets that keep ripping each other.
- Freerouting's output can't be cleaned up to this standard afterwards: its 45-degree mode allows 90-degree bends
  and chamfers corners by design.
- Freerouting ships its own MCP server (stdio). Never use bridges that default to its public cloud: the board
  leaves the machine. Prefer a JSON command line plus a result file (unrouted connections, vias, trackgeom
  counts, DRC, copper hash) on our own router.
- The KiCad IPC API needs a running KiCad window until KiCad 11, and KiCad 11 plans to drop the `pcbnew` Python
  module. Plan the router's move before upgrading.

### Small dense boards with a sequential 45-degree A* (a1200kbd ribbon adapter, 2026-12-16)
A 51 x 44 mm, 4-layer pass-through board: 31 fixed lines on B.Cu, two LFCSP-32 crosspoint chips tapping 29 of them,
In1 = GND plane, In2 = rows and power. Sequential A* (no negotiation) went from 25 failures to 0 with DRC clean
in about ten runs; what made the difference, in order of effect:
- **Topology beat every router setting.** Two chips side by side that both need the same 6 rows put six long In2
  traces exactly where the second chip's control pins had to escape (25 failing). Stacking the chips with their
  shared side facing the shared lines let the board's own fixed copper (the B.Cu lines) join the two chips; every
  row became two short hops. Before tuning costs, ask whether fixed copper can carry the shared nets.
- **Fixed escape stubs before any routing, with nested lengths.** Without stubs the first fan-out route ran along
  the tips of its neighbours' pins and sealed them in (the boxed pads then failed after about 50 expansions; a
  pad that fails in < 100 expansions is boxed, not far). Rule that worked: a straight locked stub out of every
  QFN pad; on a side whose traces all fan one way, the pin nearest the fan's end gets the shortest stub and each
  next pin STUB_STEP longer (0.85 mm + 0.30 mm x rank at 0.5 mm pitch), so the 45-degree diagonals nest. Then route
  innermost (shortest reach) first. Routes start at the stub tip in the stub's direction (A* start state with a
  direction and a full run count), and no later route may END on an unused stub tip: arrival direction is
  unconstrained, and one did, giving a 180-degree "acute" at the tip.
- **Dog-bone vias must be snapped to free columns.** On a board with fixed parallel lines, another net's via fits
  only midway between two lines (here line_x + 0.625 at 1.25 mm pitch). Placing escape vias at a fixed stub length
  shorted them onto lines (DRC: shorting_items). Compute via columns from the fixed copper.
- **Fine-pitch numbers (0.5 mm QFN, 0.6/0.3 mm vias):** parallel 45-degree fan-out needs centre spacing
  0.5/sqrt(2) = 0.354 mm; 0.15 mm track + 0.15 mm clearance needs 0.355 and fails by 1 um. A track passing between
  two staggered 0.6 mm vias on 0.5 mm pins needs via r + clearance + track/2 <= 0.5: 0.127 mm track with 0.13 mm
  clearance (0.4935) works, 0.15 mm does not. Stubs are drawn at signal width even on power nets (a 0.3 mm GND stub
  beside a 0.6 mm via failed clearance). Set the board's min connection width to the real signal width.
- **Stage order and per-stage layer cost.** Corridor groups first (rows held on In2 by F.Cu cost 3 in that stage;
  taps held on F.Cu by In2 cost 3), then the plane net (any via joins the plane, but it needs a via spot next to
  each pad: routing it last left a decoupling cap's GND pad walled in by the bus), then bus, then power.
- **Join nets by KiCad connectivity clusters**, not pad by pad: BuildConnectivity + GetConnectedItems give the
  pieces; join the piece holding an unused stub tip to the nearest piece without one, until one piece is left
  (plane net: until every piece holds a via or a plated hole). Works for pads, stubs, fixed lines and escape vias
  alike.
- **Dangling cleanup from DRC's JSON.** `kicad-cli pcb drc --format json` lists via_dangling / track_dangling
  items with their uuid; delete those, re-run DRC, undo the round if unconnected_items grew, repeat until none.
  It removed unused dog-bone vias and the stub left behind by one.
- **Python A* limits.** With a direction and run-length in the state, a 15 mm route can pass 3 million expansions.
  Weighted A* (heuristic x 1.3) and stubs that fix the start direction brought every route here well under that.
  A board of this size (about 70 connections) routes in about 10 minutes in pure Python.
- Reference copy of the router: `references/code/route_a1200kbd.py` (stubs, cluster joiner, DRC-driven dangling
  cleanup, per-stage layer costs).
- **Follow-up, same board (2026-12-16), when the pass-through became a one-connector board:**
  - **Never compare pcbnew items with `is`.** pcbnew returns a new Python wrapper on every access, so `o is t`
    is always false. A line-trim pass counted each line's own end as a joint and trimmed nothing (29 dangling
    stubs). Compare `item.m_Uuid.AsString()`.
  - **Trimming a fixed line can turn a T into a 90.** If a route joins a fixed line sideways on the line's own
    layer and the line is then cut back to that joint, the T becomes an L: a 90-degree bend (check_board caught
    it). Make nets with fixed lines join them only by a via onto the line (block moves on that layer for those
    nets), and trim to vias only.
  - **Keep vias clear of their own net's plated pads too.** A via 1.1 mm from its own 1.6 mm THT pad left a
    0.079 mm copper neck (DRC connection_width). Mark own plated pads in the via mask with via radius + clearance.
  - **Keep top-layer tracks out from under a connector housing.** Without it, a fan-out ran under the FFC
    connector's body between its two pad rows to reach the pin directly, with a staircase.
  - A connection logged as failed from one side can still be closed later from the other side when nets are
    joined by clusters. Take the final failure count from DRC's unconnected items, not from the router's log.

### Swapping a part for one JLC can assemble, without touching copper (a1200kbd ribbon adapter, 2026-12-21)
- Before re-laying out for an assembly-friendly part, look for a footprint-compatible clone in JLC/LCSC stock. Their
  parts index answers from a script: `https://jlcsearch.tscircuit.com/api/search?q=<words>&limit=40` (JSON: lcsc,
  mfr, package, stock, price, description). a1200kbd: a Molex 52044-3245 (1.25 mm 32-way through-hole FFC, not
  stocked) had a JUSHUO AFC25-S32WCC-00 (C395296, 775 in stock, $0.28) with the same hole pattern; there was no
  1.25 mm 32-way SMD part at all, so "make it SMD" would have meant a new footprint and a re-route for nothing.
- Compare against the drawing: pitch, row spacing and stagger, which row holds pin 1, drill, contact side (top or
  bottom) and cable thickness. The body outline may differ; only the holes and the entry side must match.
- Change only the value and LCSC fields in the generator and re-run the whole pipeline. A deterministic router then
  proves the copper is unchanged: same copper hash (6a46c8e4...), DRC 0/0, checker PASS (about 15 min of routing).
- JLC Economic PCBA hand-solders through-hole parts on the top side for a per-joint fee, so a THT connector does not
  force Standard PCBA. Its CPL position is the footprint origin; have them confirm placement.

### Making a bottom-pad (LGA) module hand-solderable on a routed board (webadf rev E, Sterling-LWB+, 2026-12-21)
- Owner, 2026-12-21: "can we do anything ease the soldering of those modules I have here then? - like expose a little
  more pad". The datasheet footprint kept every pad 0.37 mm inside the module's outline, and six GND pads sat in the middle.
- **Measure room per pad first, counting same-net pads as obstacles.** A clearance check that skips same-net copper
  (as DRC does) said pads 9, 11, 22 and 23 had 0.4-1.7 mm of room. In fact a same-net 0402 sat right at the module edge
  by each one (0.00-0.09 mm after lengthening). Running a pad into a same-net 0402's pad leaves the resistor on
  lopsided pads, which tombstones in reflow.
- **What worked:**
  - Lengthen only the connected pads that have room: 15 of 47, 0.9 mm (0.53 mm past the body), or 0.67 mm where the
    board edge (0.2 mm copper clearance) stops them.
  - Give connected pads with no room, and the centre GND pads, a plated 0.4 mm hole (0.76 mm square ring, mask open on
    both sides) to solder from the back: 12 of 47.
  - Leave NC pads at the datasheet size.
  - DRC stayed at 0 errors with no track moved by hand.
- **Courtyard: draw it round the pads, not as a bigger rectangle.** The rectangle round the long pads overlapped 7 parts.
  The datasheet's own rectangle plus 0.1 mm round each long pad (a SHAPE_POLY_SET union, written as an fp_poly)
  overlapped none. A 0.25 mm margin still overlapped 4 parts that the placement puts at the module edge on purpose.
- **Silkscreen:** a full outline crosses the long pads. Corner marks clear of the pads, with the pad-1 mark moved out past them.
- **A rebuild changes every track's UUID** (see "Byte-identical files need seeded UUIDs" above), so a full rebuild gave
  an 8,600-line diff. Instead:
  - splice only the module's block from the rebuilt board into the committed one, keeping its UUID;
  - apply the handful of tracks the build steps re-derived (8 here: GND stubs routed from the long pads' new centres);
  - refill zones and check that the build still reproduces the board (copper hash).
  The real diff was the module plus zone fills.
- Write the footprint change as a script that rebuilds from the datasheet positions, so a second run changes nothing.

### A cable adapter needs no router when the pin orders agree (DE10-Nano carrier rev 2, 2026-12-23)
- Two rows of connector pins in the same left-to-right order can always be joined on one layer. `scripts/bus_fan.py`
  computes it: pin, 45-degree diagonal, horizontal lane, 45-degree corner, target. 74 nets in two fans plus 8 scripted
  links on a 145 x 132 mm board: 0 unconnected, DRC 0, checker PASS on the first build, 10 s per build, no vias in the fans.
  Rev 1 took an autorouter 9 minutes and left necked-down tracks. Check the pin orders before starting any router; if they
  disagree in a few nets only, fan the rest and script or A*-route those few.
- The header beyond a two-row connector: a trace to the inner row goes down between two outer pins and ends in one
  45-degree step into its pin. Lines that pass the connector's end are just more targets of the same fan.
- If two connectors are the same thing turned by 180 degrees, compute one side and turn it. One position constant then
  moves connector, board edge, cable header and traces together; test the build with two other values of it.
- **Byte-identical output needed one more load and save.** After the UUIDs were rewritten to stable ones and the board was
  saved once, two builds held the same lines in a different order. A second LoadBoard/SaveBoard settled it.

### Find a mechanical drawing's origin before using its numbers (DE10-Nano carrier, 2026-12-23)
- A dimension table was read with (0, 0) at the board's corner; the "0" leader lines end on the centre of a mounting
  hole. The table then seemed to contradict itself, a header's inner row was taken for its outer row, and the built
  board's socket was 2.54 mm off. Every pad test passed, because the test parsed the same wrong notes.
- Follow each leader line at 400 dpi to the feature it ends on, the "0" ones first. A coordinate outside the outline, or a
  table that contradicts the drawing, means the origin is wrong: stop there.
- Check with a number from another source: overall size (here 68.59 mm = 65.41 + 3.18), a symmetry, or one caliper
  measurement between two connectors on the real board. A paper print at 1:1 on the real board catches it before fab.
- Undimensioned bodies on the same drawing can be measured from the render once the scale is known. That found a
  0.5 mm overlap of the board with a neighbouring shroud that a guessed "keep clear of x > 78" rule had let through.

### Check scripted 45-degree copper exactly, not within half a degree (DE10-Nano carrier rev 2, 2026-12-23)

- A chamfer aimed at the wrong next point ended 12 um off: 0.36 degrees off 45, and a 46 mm "horizontal" run that was not
  level. `check_board.py` said PASS, because its tolerance is 0.5 degrees. DRC does not look at angles.
- When a script computes the copper, add a board test that every segment has dx = 0, dy = 0 or |dx| = |dy| within 0.5 um. Keep
  the tolerance for routers and hand edits only.
- Listing the copper difference between the old and the new board (segments removed and added, per net) showed the odd
  coordinate at once. Make that list after every change to a reviewed board; the re-review needs it anyway.
- Two more lanes at the outside of a planar fan shift every other lane of that group. Reserve lanes for spare conductors
  in the first layout (here 18 reviewed nets moved for 2 new ones).

### Closing a small dense board: low first present cost, high history cap, then renegotiate the leftovers (PLCC-84 capture adapter, 239 nets, 2026-12-23)

- **Layers first.** Same router and netlist: with 2 signal layers (4-layer board) 130 nets were in conflict at round 7; with 3
  signal layers (6-layer: signal, ground, signal, power, ground, signal) 75 and 76. The 4-layer run took 2700 s to get there.
  Compare at equal rounds and switch early.
- **Present cost.** Starting at 0.6 per grid point made the first rounds far too slow; 0.1 rising to a cap of 3.0 worked.
- **History.** A cap of 400 um with 40 um steps levelled out at 41-58 nets in conflict; 8000 um with 200 um steps reached 28 (one run
  each).
- **Renegotiating a nearly closed board worked here**, unlike the regional negotiation on the 700-net board: keep all routes, start
  with only the open nets at present cost 0.5, let conflicts spread and settle, then last-mile. 4 open nets went to 1 in
  one pass and to 0 in the next. Last-mile alone, with chained rip-up, had stayed at 4 to 5 open.
- **When going on from saved routes, use the search's hard clearances to decide what still fits**, without its extra margins. With the
  negotiation's own "contested" test 79 good nets were flagged; with the hard checks 235 of 239 were kept.
- **Inner signal layers need the board-edge and hole keepouts too.** Without them the first run gave 21 copper-edge errors.
- Never put a plane via's capacitor over another net's strip on the power layer: two capacitors stayed unconnected although
  every signal was routed. Check plane vias against zone outlines before a run.

### A chip's warning text must name full part numbers, not a mark (PLCC-84 capture adapter review, 2026-12-23)

- The silkscreen named the right chip by a word printed on it. A pin-incompatible version carries the same word, with its substrate bias on a
  pin that is ground on the board. Print the allowed full numbers and the forbidden ones, on both sides.
- Build the list per number from the maker's own history or bondout tables. A dash number on a drawing can mean another part than the same
  number on the chip. "Same except one pin" is not compatible until that pin's net on the motherboard is checked too.
- Keep the list as data, make the silkscreen from it, and test the text: numbers equal to the data, 1 mm or taller, box clear of
  every via and pad (one line touched a via, and DRC does not report text on a tented via).
- Text between a plug's pads on the back is hidden once the plug is soldered. Put it where it stays visible.

### An adapter over a populated board: plan its height for the worst case (PLCC-84 capture adapter review, 2026-12-23)

- Board data gives the parts under the adapter in plan, not their heights. Header tails (1.5-2 mm) take their share of the gap. Until
  heights are measured, plan on the taller plug (here 9.3 mm, not 7.2 mm), trim the tails, and put an insulating sheet under the headers.
- Headers outside the line of the standoffs (here 16-42 mm) lever the plug out when a cable is pushed on: plug cables in first.
- A second via at each supply pin of the plug could be added after routing: four vias, no track moved. Search straight in line first, then one
  45-degree branch, and let DRC judge: a hand-written spot search forgot to check the branch against vias.
- pcbnew's Python does not write a stackup. Insert the `(stackup)` block as text before the zone fill, with the fab's build name in the notes.


### A fab package: check the finished files, not the generator (PLCC-84 capture adapter and DE10-Nano carrier rev 2, 2026-12-23)

- KiCad writes reference and pin number of every pad into the outer copper Gerbers (`%TO.P`). So `scripts/check_fab.py` can compare
  each CPL line with the pads themselves: 118 and 4 parts, largest position error 0.0000 mm, pin 1 of 8 ICs right. Run it on an
  older board that was built and works as a control: same part numbers and rotation offsets there (117 parts) passed too.
- The rotation offsets (TSSOP and SOIC +270, SOT-23 +180, LED 0) are a convention, not JLC's library. Put a table "pin 1 as seen from the top"
  in the order sheet, so the placement preview can be judged part by part.
- **The table was wrong for 2 of 13 kinds on one small carrier** (A1200 carrier, 2027-01-02, seen in the order page's preview): an AP2112K in "SOT-25-5" lies in JLC's
  library with its three pins down at rotation 0, a quarter turn from the SOT-23 rule, and a 200-pin SO-DIMM socket lies with its latches down. TSSOP-14 and -48 and the small
  passives were right. A package check that uses the same table says PASS, so it proves nothing here. Ask for a picture of the preview before the order is paid, for every
  board and every variant made from the same table; keep the correction by LCSC code, not by package, and give it to `check_fab.py --seen CODE=DEG`.
- **On a dense 6-layer module the same table was wrong for 10 of 29 oriented parts** (FPGA module, 2027-01-02): a 90-ball BGA, two WSONs, a QFN-60, SOT-23-6 and SOT-25-5 parts and a polarised inductor.
  Two codes of one regulator family (3.3 V and 2.5 V) lie a quarter turn apart in JLC's library, so one code says nothing about the next. What worked: draw the board's own pin 1 over the preview picture
  (calibrate on the board outline), compare it with JLC's pink dot per part, and compute the turn. JLC's angle counts counter-clockwise seen from the part's own side on BOTH sides (checked on parts used
  on both). A part without a 3D model (the FPGA here) shows only bare pads: name its ball A1 corner in the order remark and have JLC confirm it. LED marks are too small in a full-board picture: zoom in; they are a minus (cathode)
  and a plus (anode), not a diode symbol, and KiCad's pad 1 is the cathode. The 0402 LEDs here were right without a correction.
- **A part with an LCSC code is not always JLC's to fit.** Decide by who fits it (a hand-fitted list), not by whether a code exists. KiCad's
  raw position file also lists hand-fitted parts and fiducials: cut it to the assembled parts, or somebody uploads it.
- **A named stackup can rule out Economic assembly.** JLC's assembly page (2026-12-23): Economic takes 2, 4 or 6 layers, one side, standard
  stackups only; Standard takes all stackups but needs edge rails and fiducials. 11 parts were under 5 mm from the edge.
- JLC's PCB page (2026-12-23): no HASL on 6 layers (ENIG or OSP); epoxy filled and capped vias are the 6-layer default.
- The top stencil opens the pads of unfitted parts too. Harmless for an empty 0603, but say so in the order sheet.

### A board that plugs into another board: check the outline against the exact revision of the host (PLCC-84 capture adapter, 2026-12-23)

- The host changed to another revision after placement. Published board data (pads, silkscreen) turned into the adapter's frame through the shared
  socket's pins gave the answer by script: 30 host parts under the outline, one tall capacitor 0.42 mm from a corner.
- **Measure to the part's body, not its pads.** That capacitor's pads were 2.3 mm away, its silkscreen circle 0.42 mm.
- **Tall parts lean.** At 10 mm height, 0.42 mm is a lean of 2.4 degrees. Keep a few millimetres from tall parts, or cut the
  corner: here nothing but plane copper was within 11 mm of it.
- Calibrate each data layer first: a mirrored axis fitted the socket's own holes perfectly, because the socket is symmetric. All pads
  of the board decided it (2437 of 2580 on a hole, against 163).
- **Cutting a corner late is cheap if the outline is one list in the script** (same board, 2026-12-24): a 13.7 mm 45-degree cut changed only the three plane
  layers. Two traps: a keepout made as the box round each edge covers the whole corner once an edge is slanted, so build it along the edge;
  and KiCad moves the seams of a plane's holes far from the change, so compare filled area, not polygon points.

### One adapter for every version of a chip (universal PLCC-84 capture adapter, schematic stage, 2026-12-27)

- **Name the nets after the pins (P01 to P84), not after signals.** The pinouts are data: one table per pinout, one line per part number.
  24 part numbers in 5 pinouts gave one circuit.
- **Only pins with the same supply on every version may touch a plane:** 3 of 84 here. Two pins that are ground on some versions carry a signal or a
  negative substrate voltage (VBB) on others, so they get a short wide track and their own net class.
- **A 5 V tolerant input does not protect a pin that can be negative.** Its clamp to ground conducts with power on and off, and loads the pin.
  Leave the pin untapped, make the link open as delivered, or couple by a capacitor with the clamp **behind** it. With AC coupling
  a 5 V swing round a 1.5 V bias reaches -1 V: a clamp is needed there too.
- **An AC-coupled tap needs a comparator, not a Schmitt gate,** when the swing is only guaranteed to be 2 V. The gate's threshold spread missed it by
  0.16 to 0.32 V with all limits at once and 40 to 60 % duty; a comparator against its own bias kept 0.13 V or more. Calculate with every limit
  at once: the nominal case had shown +0.19 V.
- **Pin the exact order number of every part in a test.** The assembler orders by it: a bus-hold variant's number passed 75 tests, and so did
  a mirrored plug footprint.
- **Test every version in every setting on the exported netlist:** no plane, no output, no second chip pin, no load on VBB. Feed the test
  faults too, or it proves nothing. The review removed two of three settings; the harmful position must never be the delivered one.
- **Count crossings before placement.** With buffer channels in socket order the chip side has 0; a cable pinout fixed by an older board
  left 55. One wire alone caused 15.
- **The same chip can sit turned a quarter in another revision of the same machine.** Compare what lies on each side of pin 1 before
  choosing where the cable leaves. Find pin 1 from the printed 1, the socket's arrow and cut corner, and check it with a supply pin's filter part.
  A paint dot on the chip was at another corner.

### Measuring a host board from photos (same board, 2026-12-27)

- Take the scale from parts of known pitch (a 40-pin and a 48-pin DIP) and compare with the ruler: here within 3 %.
- **Do not measure in close-ups.** The socket top looked 18 % larger than the board under it; a part 1.9 mm away seemed to touch the socket.
- Photos from above give no heights. Ask for them separately, with one side view.

### Check a socket's life cycle again for every new board (same board, 2026-12-27)

- The 3M 8484-11B1-RK-TP PLCC-84 socket is obsolete (235 left at one distributor). Mill-Max 940-44-084-24-000000 and
  Assmann A-CCS 084-Z-T have the same hole pattern.
- KiCad's stock PLCC-84 socket drills 0.8 mm; Mill-Max asks for at least 0.89. Copy the footprint with 0.9 mm holes and test all
  84 pad positions against the maker's numbered pattern, which may be drawn turned by 180 degrees.

### BGA fan-out: a via under every ball costs layers (ECP5 boards, 2026-12-30)

The owner showed the back of a commercial FPGA module with a 0.8 mm, 256-ball chip and asked for the same fan-out "to
reduce layers". What that board does, and what to copy:
- **The outer rings leave on the top layer with no via at all.** Only the deeper balls get a via. Without vias under
  the outer rings, the lower layer has a wide free margin there and the inner rings run straight out.
- **The tracks reach the edge connector in the connector's own order**, in wide parallel 45-degree bundles that never
  cross. FPGA pins are free: choose each ball from where its net goes (side first, then the shallowest ring), before
  the schematic is frozen. Keep an old ball map only if something outside the board depends on it.
- **The decoupling capacitors stand on the back under the core**, between the power vias, where no signal passes.
- **Only nets that are used get a ball and a finger.** A module that leads out every spare pin pays for it in layers.
  On the board being planned the host used 68 of 104 pins.

Measured with `scripts/bga_escape.py` (0.8 mm pitch, 0.4 mm pads, 0.45 mm vias, routing layers for the array alone):

| Chip | Via under every ball | Outer rings on top without vias |
|---|---|---|
| 256 balls, 180 signals, 0.127/0.1 mm (ralice drop-in's net list) | top + 3 | **top + 1** |
| 381 balls, all 234 signals, 0.1/0.1 mm | top + 3 | top + 1, and 6 balls on a third |
| 381 balls, all signals, 0.09/0.09 mm, 0.4 mm vias, or vias in the pads | - | top + 1 |

ralice's drop-in had a dog-bone on every ball with a net and needed 8 layers. The count above is only the array: that
board also had 80 paths crossing its switch ring twice, and leaving the outer two rings without vias was tried there and
made its length-critical group too long. So run the tool first, plan pins and placement together with it, and treat the
result as a lower bound, not a promise.

**Do it at schematic time.** Run the tool with the planned ball use before you choose the layer count. If one layer is
missing by a few balls, move those nets to shallower balls or drop spare nets first; finer tracks or filled vias in the
pads come after that, and another layer pair last.

### Pin plan and schematic from code, before layout (ECP5-381 module board, 2026-12-30)

- **Let a program choose the balls.** Each net asks for a place along the chip's outline, taken from the connector finger or chip ball it goes
  to; a minimum-cost assignment keeps that order and prefers the outer rings. 211 of 226 I/O balls plus the fixed ones came out on top + 1
  routing layer at the first try (103 on top, 108 below, 0.1/0.1 mm). The map goes straight into `bga_escape.py`, and a test keeps it at two layers.
- **One wide memory in a ball package beats two narrow TSOPs.** One 32-bit BGA90 is 8 x 13 mm (104 mm2) against about 530 mm2 for two TSOP-II-54, and clock,
  address and command lines have one load each. Check stock in both packages before settling: the parts in stock differed.
- **Read a socket's signals from the wiring, not from net names.** Two nets of the host were named after FPGA pads that do not exist. Following
  them through the bus switches gave the real signals; the other names were checked the same way.
- **Print pin name against net for every chip** from the exported netlist and read it once. ERC does not see a swapped pin when both pins are passive or both are
  bidirectional. Keep a test that every ground pin is on ground and every supply pin on a supply.
- A symbol typed from memory gets a VERIFY mark until it is checked against the maker's data sheet; a ball count and a bus count do not catch swapped balls.

### Data-sheet pass and first placement of the ECP5-381 module board (2026-12-30)

- **Do the data-sheet pass before layout, and count the power budget in it.** It changed eight things in a schematic that had passed ERC and a pin-name read: two ideal
  diodes rated 1.5 A against a 2 A load, a crystal with 20 pF load on 15 pF capacitors, a terminator across a clock input that ends the line itself, a clock wired to two
  inputs where one feeds both blocks, unused serial receivers left open, missing supply ferrites, a missing series resistor and a missing capacitor.
- **Check a socket's key by measuring a module that fits.** A photo of the present module gave the notch position between two fingers as a fraction of the gap (57 %;
  the two standard outlines are 57 % and 36 %). The maker's 3D model in the project was of another variant and would have misled.
- **Find out what lies under a plug-in board before placing it.** The host's parts under the first 19 mm allow only flat parts there. Put the limit in the placer and in a test.
- **A stock footprint's courtyard may not be your part's.** The radio module without antenna shares its pads with the antenna version, whose courtyard reserves
  43 x 20 mm. Copy the footprint and give it the right outline; do not override it only in the placer, or DRC reports it 80 times.
- **A thermal-pad footprint has copper on the other side.** Block those pads (and drilled ones) on both sides, for parts placed before and after.
- **Put a chip on the side where its balls are.** The first floor plan had the MCU on the left, its FPGA pins on the right: 40-46 mm on eight nets. Look at the longest nets of
  the first placement before anything else. **But never trade a high-speed connector for it:** swapping two connectors on the edge shortened
  those slow nets and put the MCU between the FPGA's serial lanes and their connector, with the coupling capacitors scattered over both sides up to 6 mm apart. Slow
  controller nets may be 40 mm long. (module board, 2026-12-30)
- **High-speed lanes are placed first, as one fixed group:** connector straight in line with the serial balls, each pair's capacitors side by side on one side, and a
  test that says so (same side, at most 1.05 mm apart). Where a pair would cross itself, exchange P and N in the schematic if the chip can invert that lane, and write the
  needed register setting in the specification. (module board, 2026-12-30)
- **Height of a plug-in board:** big chips low, just above the fingers, connectors along the outer edge, tall connectors over flat parts of the other side: 58 -> 46 mm with
  the same parts. Check the shell pins of through-hole connectors against what stands behind them. (module board, 2026-12-30)
- **An edge connector's outline is a U, not a block.** Its bounding box made the placer treat 26 mm of free board as taken; model fingers and latch arms as separate boxes.
  When a placer says "no place" on a half-empty board, print its blocked boxes first. (module board, 2026-12-30)
- **Check neighbours through a coarse grid of cells** in a placer instead of against every box: over 60 s -> 10 to 35 s a run. (module board, 2026-12-30)
- **Ask early whether one USB-C port can do the work of two.** A 24-pin port has its own pins for USB 2.0, the fast lanes and 5 V. Check in the data sheets: the CC chip
  pulls down without power and at reset (a blank board must still get 5 V), the 5 V output switch is off by default and blocks backwards, at most 10 uF on VBUS.
  It saved a 16-pin connector and about 100 mm2. (module board, 2026-12-30)
- **Look for the short-body version of a connector:** a push-pull microSD socket is 5.5 mm deep against 15 to 17 mm for the common ones; the card stands out about 10 mm.
  (module board, 2026-12-30)
- **pcbnew:** a footprint must be on a board before `Flip` (else it crashes); load each library footprint once through one plugin object and copy it.

### First copper: high-speed lanes from a BGA to a USB-C connector (ECP5-381 module board, 2026-12-30)
- **Check a library BGA footprint against the chip maker's own pad table.** KiCad's 381-ball ECP5 footprint has 0.60 mm copper with a 0.50 mm
  mask opening; Lattice's note (FPGA-TN-02024 5.7, table 3.2) asks for a 0.30 mm opening. With 0.40 mm copper the gap between balls grows from
  0.20 to 0.40 mm. An older copy of the same note on a mirror had other numbers: take the current one from the maker.
- **Look for missing balls in the outermost row.** A pair one row in leaves through such a gap (1.6 mm between neighbours) on the top, no via.
  One conductor goes straight, the other joins it with one 45-degree turn.
- **Change a pair's spacing only at a turn, a pad or a via.** The two tracks of a 45-degree pair may meet the next straight run at any spacing, because
  each corner sits where its own two lines cross. So 0.27 mm pitch becomes the connector's 0.5 mm with no jog.
- **Skew mostly cancels itself.** With 45-degree turns only, a track is longer than its straight run by 0.41 x its sideways travel. Choosing at the ball which
  conductor goes straight brought three of four lanes to under 0.1 mm without any meander; the fourth has 0.43 mm (under 3 ps).
- **A two-row USB-C connector:** front-row lanes stay on the top, rear-row lanes go down and come up between the rows (0.4 mm vias at the
  0.5 mm pin pitch, 0.1 mm apart). One protection chip per lane, turned so that the unused half points away, keeps every lane straight.
- **Give copied footprints their own ids.** pcbnew.FOOTPRINT(cached) keeps the ids of its source, and KiCad's rule check then names the wrong part:
  it reported a capacitor 30 mm away as overlapping the FPGA. Ids made from each item's content also make the saved file repeatable, once tracks,
  vias and zones are sorted. pcbnew's zone filler crashed on a board that was never saved and loaded.

### A 32-bit memory bus between two BGAs on two layers (ECP5-381 module board, 2026-12-30)
- **Choose pins and paths together.** With the pins fixed first, the grid router left 39 of 60 memory connections open in its first pass (59 s).
  With any free ball of two banks allowed for any signal, an exact solver routed 58 of 58 on the two outer layers in about a minute, 50 vias, longest
  22.4 mm (`scripts/bus_ilp.py`). This works because the FPGA's pins are interchangeable; check bank voltage and clock pins first.
- **Put the drawing rules in the model.** A plain minimum-cost flow also found 58 of 58, but with square corners against balls that cannot be cut at
  45 degrees: 33 paths could not be redrawn and negotiation still left 14 open. The same grid with 45-degree rules in an integer model needed no router.
- **A cost per bend made the model hard** (55% gap after 85 s instead of solved in 45 s). Solve without it, then redraw each path in turn with the
  fewest bends while the others stand.
- **Order: bus first, small parts after.** The bus copper is drawn before the capacitors and resistors are placed, and the placer keeps clear of it.
  Reserve the memory's middle channel for its capacitors in the model: it cost no signal.
- **KiCad's DRC report stops at 499 unconnected items.** On a part-routed board a completeness test that filters that list can miss an open net. Take
  the net off every pad outside the group first, then check that the list is short.
- **Via in pad:** the board maker used here advertises filled and capped vias free on six layers, but charges for a 0.2 mm hole with a ring under 0.45 mm.

### A display bus, slow buses and clocks around the same FPGA (ECP5-381 module board, 2026-12-30)
- **Give each bus a row of gates at the edge of the ball field.** Outside the gates the way to the chip is a plain fan drawn by hand-written rules;
  inside them the solver picks balls and paths. 23 signals took 1 s; six card signals joined the 58 of the memory model at no extra solving time (45 s).
- **Fix the first step's direction at a gate** (45 degrees at most from the way the track goes on). Without that the model and the outer track met in a
  90-degree corner.
- **Let the solver say "impossible".** 16 display lines on the top alone were proven infeasible in seconds, so two of them dip to the bottom at the
  FPGA. A router would only have failed without telling why.
- **Series resistors and oscillators belong in the drawing, not in the placer's hands.** A placer that pulls parts towards all their nets put three clock
  resistors at the far end and the 25 MHz oscillator 40 mm from its ball. List them as net, net, place and direction with the bus copper.
- **Always run an unchanged control copy through the fault tests.** Here KiCad's rule check ran on a copied board without the project file beside it, so
  it failed on every copy and "caught" all 18 faults, one of which nothing else covered. Copy the project's rules along, and expect the control to pass.

### Many supplies on one and a half inner layers (ECP5-381 module board, 2026-12-30)
- **Dividing a power layer is a routing problem: negotiate it.** 13 supplies besides ground, 716 pads. Joining the vias of one net after the other left 71 vias cut
  off. Letting all nets search again and again with rising prices for shared cells (0.2 mm grid, two layers, a small C program) settled in 18 rounds with
  none left, in about a second; then the areas grow into what is free.
- **Let the plane's own net take part.** Strips of other supplies in the 3.3 V plane cut off the 3.3 V regulator's own coil until 3.3 V negotiated too.
- **Joined is not enough: calculate the voltage drop.** A sheet model on a 0.1 mm grid takes 4 s for 13 nets. It found the FPGA core fed through one
  gap in the ball field (54 mV of 1.1 V at 1 A), closed in by a weak supply's ring round the core. Moving the regulator 25 mm nearer did not help; pushing the weak
  supplies to the other layer did (16 mV). Draw where the voltage falls before changing anything.
- **Plane clearance under a 0.8 mm BGA:** 0.45 mm vias leave 0.35 mm; with 0.15 mm clearance 0.05 mm of copper is left, less than the fill's least width.
  0.10 mm leaves 0.15 mm.
- **KiCad reads a zone's second outline as a hole.** An area of several pieces, saved as one zone, came back mostly empty. One zone for each piece, without
  holes, the smaller ones with the higher priority.
- **pcbnew.ZONE.SetOutline takes the object over** and Python frees it too: a crash at the next save. Append the points to z.Outline().
- **A board copied without its project file gets the default 0.2 mm clearance.** Trial boards then showed cuts that were not there.
- **A capacitor under a dense bus can have no via at all.** Test for via room when placing decoupling, not after.
- **KiCad 10's zone fill is not repeatable:** 7 of 25 fills of one board gave other outline points (area within 0.001 %). Compare boards without `filled_polygon`,
  and keep the fill out of ids and sort keys. Limiting KiCad to one thread in kicad_advanced did not change it.

### 68 signals from a BGA to an edge connector on two layers (ECP5-381 module board, 2026-12-30)
- **Plan the fan before the escape.** Between a row of gates below the ball field and the fingers every line needs a level of its own, so the height sets
  how many lines cross one place on a layer: (gate row to pad heads - 0.8 mm) / 0.2 mm pitch. A scan over gate row, middle and share of the layers takes
  seconds and shows which splits fit; only those go to the escape solver (minutes each). The solver's first answer had no room for its fan.
- **No sideways run beside the pads.** Fingers fill their whole length on their layer, and a line that changes side at a finger's head blocks both. The
  lowest level lies above both (2.8 mm from the edge for 2.35 mm pads). Forgetting it gave 19 errors; the paper check had passed.
- **Solve clocks and bus in one model.** Two clock paths fixed first walled off 8 to 15 of 66 signals; as a second flow that may only end on clock balls,
  all 68 fitted.
- **"As many as possible" finds the culprit.** When a model is infeasible, let every signal be left out at a price: the list of those left out points at it.
- **Every later step must know the special rules.** The clean-up after the solver moved a clock to an ordinary ball. A test that reads the ball's function caught it.
- **A model's edge can make it infeasible.** The same split failed with a gate on the edge and was solved with 1.6 mm more room.
- **Gates: the first step straight on, and 0.51 mm before the first turn,** or a turn on each side of the gate adds up to a 90, a jog or worse.
- **A short way to the side is one 45-degree line,** not two chamfers; parallel ones can share a level. It took the staircases off the clocks.
- **Remembering answers in a placement search:** keep verdicts only against copper that stands still, and drop them when anything stays behind after a trial.
  Prove it: one build with and one without the memory must be the same. The first version stacked 8 vias on one spot.
- **Strips before patches.** When supply areas grow, strips get their full width before vias get their surroundings; otherwise a neighbour's patch cut a
  strip that the search had counted as joined. A wider strip rule for all closed the gap too, but took the core supply from 0.8 to 3.0 % loss.

### The leftover signals: cut demand before running the router longer (ECP5-381 module board, 2026-12-30)

Stage: 108 nets, 164 connections left on two signal layers after all buses were frozen.

- **A flat conflict count means demand, not tuning.** Negotiation stood at about 80 nets in conflict. A present cost cap
  from 30 to 200, a history weight of 5 and 60 rounds changed nothing (79-88). Dropping signals did: 80, then 67, then 53-58.
  Look for these first: status lines that JTAG can read as well, a second link between two chips, spare header pins, and
  external pull resistors where both chips have internal ones (check each against its data sheet's reset state).
- **Strap a chip instead of talking to it.** A display transmitter with configuration pins needs no I2C, interrupt, or
  power-down lines, so five nets and three resistors go at once.
- **Freeze a bus only after every ball behind it has a way out.** 19 inner balls were stuck behind frozen buses. One
  joint integer model of all signals on that side of the FPGA, late ones included, solved it. Signals that all fit one
  by one can still fail together: when exactly one net has no way, look for one fixed path that took its only exit
  (here the clock, which was routed first) and close those points to it.
- **Let the model choose balls and gates.** Forced pairs and forced order cost ways out. Fix only true pairs and clocks.
- **Run a floor check before each negotiation** (each net alone through the frozen copper): 7 s against 10 minutes, and a
  net that is blocked alone never lets a round finish. 10 of 108 were blocked: gates against a frozen neighbour,
  resistors beside a gate, parts in front of a fine-pitch pin.
- **The router must be able to start at the open end of a frozen track**, with that track's direction, not only at pads.
- **Work out the grid margin, don't guess it.** If both ends of a step of half length h are at least D from copper, the middle
  is at least sqrt(D^2 - h^2) away. That allowed 4-6 um instead of 26-37 um, and freed gates 0.175 mm from a via.
- **Read which balls the placement needs reserved.** Reserve channels in the placer for signals not drawn yet, put pull
  resistors at the pin or gate early, and place far capacitors last.
- **Check that last-mile rip-up is switched on.** `LAST_MILE` is 0 by default in the copied router.
- **A through-hole supply pin counts as an end of its supply area.** The area builder only knew vias, so a header's 5 V
  pin stayed open.

### Closing with sideways moves, and not searching for ways that don't exist (ECP5-381 module board, 2026-12-30)

Stage: 89 nets, 137 connections on two signal layers, four placement variants (`drift` and `flood` in `references/code/`).

- **Profile a stalled closing run before giving it more hours.** Nearly all its time went on searches with no answer: 8-15 s each,
  up to the cap of 20 million points, for a pad that was simply boxed in. A plain flood fill (`flood` in `route_core_lenice.c`,
  run once a clean search has used 20,000 points) proves "no way" in milliseconds. A try fell from about 5 s to 0.7 s, and
  the answers were the same as without it on 400 random mazes. Give the remaining failing searches small caps as well.
- **Keep ties.** `last_mile` keeps a try only if fewer connections are open, so it stops in the first dead end: 13, 15, 16
  and 15 open after 25 minutes. `drift` also keeps a try that leaves as many open, and draws the net, the price and the
  order by chance: 10, 11, 11 and 11 after 75 seconds, then 7-8 after ten minutes. Then it goes flat as well.
- **Pushing whole nets out of the way (a queue with rising prices) did not work here:** it hovered at 40-60 open.
- **What stays open names the waste.** List the ends of the nets that stay open in several variants. Here three went to
  pull-ups on the far side of a chip, and four were status lines that another chip reports anyway. That took 11 of the
  137 connections away.
- **Parts that belong in a gap need an exception from the keep-away ring round the chips**, or the placer sends them 13 mm away.

### From a few open nets to none, and what a clean DRC does not show (ECP5-381 module board, 2026-12-30)

Two signal layers, 78 nets left for the router. Code: `references/code/grid_route_2layer.py` with `route_core_2layer.c` (keep-outs, inner
outline, fixed track ends with a direction, `reach`).

- **Closing.** Dropping a few signals that another chip reports anyway and moving one chip by 1 mm took 5-10 open to 0. After that, all 80 nets
  (121 links) closed from nothing in 291 s: negotiation, then straight into `drift`. Accept a try that is one worse, up to three above the best.
- **Ask `reach` once before a search gets a large window**: a flood fill says whether any way exists.
- **A straightening pass must know the direction of fixed track ends**, or it makes corners where its line meets fixed copper.
- **Fixed copper changed after routing? Reopen only the nets it hits.** New power vias hit 17 nets (28 links): closed in 285 s, one seed of three.
  A later change (24 links, 12 nets): 31 s and 108 s, two of three. Run a few seeds side by side.
- **DRC does not see current.** With 0 errors and 0 unconnected, a 1.5 A supply had one via and a switching node was 0.1 mm wide. Keep a table
  (part, pin -> ampere), give each pad a via per 0.7 A (0.2 mm hole), draw switching nodes as wide as the chip's pad, and test it.
- **DRC does not see an edge connector's contact area either.** Supply vias stood in the gold fingers where the socket's springs rub. Start the
  via search at the finger's head and test: no via there, no track except one straight down inside its own finger.
- **Nor does it see capacitors far from their pins.** Measure pin -> nearest capacitor of the same net. A net spread over the board can have all
  its capacitors at one end: the USB connector's was 42 mm away. Moving capacitors once the signals stand gained little (5 placed or moved; few
  had room), so reserve that room before routing.
- **Putting a part back after a failed move: restore its copper exactly.** Finding it again left two ground pads open.
- **Mutants need an untouched control.** It showed that a new test was wrong, not the board.
- Plan supply areas round the finished signal vias. Resistors to one supply may share a via. A light and its resistor belong side by side.

### A two-signal-layer carrier: 150-pin slot, seven bus chips, SO-DIMM socket (2026-12-31)

40 parts, 146 routed nets, four layers (signals, ground, supply, signals), 0.13 mm tracks, vias 0.5/0.3 mm, `grid_route_2layer.py`.

- **Start the present-congestion price low.** At 0.6 from round one the shared ground priced itself out and rounds took minutes. 0.03, growing
  1.6x to a cap of 1.5, with small rip-up windows first (4 mm), gave rounds of 10-20 s.
- **Width decided it, not effort.** With the chips close to the socket a run stuck at 4 open after 25 min; 2.5 mm more channel closed in 861 s.
  A run with 0.15 mm tracks was further behind and was stopped. A higher history cap was no better (67 against 57 conflicts at round 7).
- **Straightening staircases after closing:** re-route only the nets that have them on the bare board, with a minimum run of 1.02 mm, and let a
  net that finds no better way keep its old copper. Without that fallback two runs hung at 2-3 open; with it all stayed connected.
  Give clocks and strobes the 1.02 mm minimum from the first round, so that they never need it.
- **Look at the outline before routing.** A photo of an existing card for the same slot showed two outline faults (board over the connector's
  mouth, no room for a neighbour), which cost a full re-route. Ask for such a photo first.
- **Check the board's size against the maker's price steps** (100 x 100 mm) before routing; 101 mm would have cost more for nothing.
- **Supply drop on the plane:** solve the filled polygon as a resistor grid (0.1 mm, 1 mohm per square for 0.5 oz). It takes seconds.

### The same carrier for a 120-pin stacking bus: what the second variant taught (2027-01-01)

41 parts, 60 signals to the SO-DIMM socket, two rows of 120 through-hole pins, four layers, generated from the first card's scripts.

- **"All connected" from the router is a claim; KiCad's DRC is the answer.** The router reported 0 open, DRC 1 unconnected: the straightener had
  moved a track off a via that stood in the *middle* of a segment (0.42 mm beside it). It protected T joints at track ends, not vias inside a
  segment. Fixed in both `grid_route_*.py` copies (`_vias_inside`, and `_pieces`: a net that falls into more pieces keeps its old copper),
  with a test that fails without the fix. Run DRC after every pass that moves copper, and put nets that DRC calls cut or dangling on the
  next tidy pass's list.
- **Channel width again:** at round 39 the card with 2.6 mm more channel had 29 nets in conflict against 55, and closed in 1661 s; the narrow one
  was still at 7 open then. Run both widths side by side when the size matters, and give the small one its chance.
- **Size only matters at a price step.** A connector fixed the card's depth at 95 mm, so making it narrower than 100 mm saved nothing.
- **Reuse the module's pin plan** when a second carrier takes the same module: keep the signal-to-pin table identical and pin it with a hash in
  a test, so one FPGA file fits both carriers.
- **Two sources for a connector's pins:** the maker's card template and the maker's own adapter board agreed on all 120 pins and places. Compare
  them by script, numbers and coordinates, before drawing anything.
- **Render the assembly, not only the board:** export the module as STEP (`kicad-cli pcb export step --subst-models --user-origin 0x0mm`), attach
  it to the socket's footprint in a scratch copy, and add plain VRML boxes for parts without a model. It shows a wrong way round at once.

### Pull-ups that hold drivers off must beat the FPGA's own pull-down (two carriers, 2027-01-01)
- Before configuration an ECP5's user pins are three-stated with a weak pull-down of 30 to 150 uA (data sheet table 3.7, sysCONFIG guide). Through a 10k pull-up that is up to 1.5 V: an
  enable meant to sit high may sit at 1.8 V, below the 2.0 V a 74LVC input needs. Bus drivers could then be half on at every power-up. "10k is a normal pull-up" passed the review; the sum did not.
- Work it out for each line: supply at its lowest - R at its highest x (FPGA pull + FPGA leakage + 5 uA per chip input) must stay above VIH with margin. 4.7k gave 2.3 V or more here. Put the sum in a test that reads the
  board's values.
- Found after the fab package was made, but before the order: a changed value in the same footprint left Gerbers and placement file byte for byte the same in content; only the BOM changed. Compare the unpacked files to prove it.

### Ordering a small six-layer board with gold fingers at JLCPCB (same board, read on 2026-12-30: check again)

- Stackup JLC06101H-3313 is six layers at 1.0 mm (0.0994 mm prepreg, er 4.1; inner copper 15.2 um). Vias are filled and capped as standard on six layers.
- Two-sided assembly means Standard, not Economic: at least 70 x 70 mm, so a smaller board gets rails. Say where they may not go: fingers,
  key slot, latch notches, connector openings.
- Gold fingers need ENIG. No bevel on boards under 50 x 50 mm.
- Compare the connector's full order number, suffix included, with the list in the land pattern's name or description.
- `check_fab.py` knows no zero turn for QFN, BGA, WSON or connectors. List where pin 1 must be seen and compare it with the order preview.
