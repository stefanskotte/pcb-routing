# If Freerouting is ever used again: known traps (Freerouting 1.9 to 2.5)

- **Shared settings file.** It reads `~/Library/Application Support/freerouting/freerouting.json`, which other projects
  write. One machine's copy had an ignore list that silently skipped every Power-class net. Give each run an empty
  home: `-Duser.home=<workdir>/freerouting-home`.
- **Its own fan-out** puts an escape via on every SMD pin: `--router.fanout.enabled=false`.
- **Neck-down** narrows tracks to about 0.075 mm, even on clock nets: `--router.automatic_neckdown=false`.
  `--router.neck_width_um` does not set a floor.
- **Optimizer** rips up and re-routes for score only, for hours: turn it off, or `--router.optimizer.max_threads=1`.
- **`-inc`** (ignore net classes) does nothing when run headless in 2.x. To route a subset, filter the nets out of the
  DSN instead; their pins stay in as obstacles.
- **Pass count:** `-mp` is deprecated; use `--router.autorouter.max_passes=N`. Version 1.9 restarts the count on every
  run.
- **45-degree mode** needs `(snap_angle fortyfive_degree)` added to the DSN structure, because KiCad writes none. It
  still leaves short jogs.
- **Pad clearance overrides** (for example 0.5 mm on test pads) are not exported to the DSN; add them as a class.
- **KiCad exports every rule area as a keepout**, including ones that forbid nothing: drop those from the DSN.
- **About 450 false "violations"** reported on import: vias 0.15-0.2 mm from the rounded corner of a roundrect pad
  (Freerouting squares the corner off), vias inside their own pour keepouts, and same-net via pairs. KiCad DRC is the
  authority.
- **Java:** Freerouting 2.0-2.1 needs Java 21; 2.2-2.5 need Java 25. Pin both the jar and the JDK by SHA-256.
- **SES import** without stripping the placement block moves parts back to where they stood when the session was
  routed.
