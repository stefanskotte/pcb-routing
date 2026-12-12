# pcb-routing

A Claude Code skill: a routing standard for KiCad boards, with a checker and a corner-fixing tool that work on any board.

Install it for all projects:

    git clone https://github.com/stefanskotte/pcb-routing.git ~/.claude/skills/pcb-routing

Use the tools without Claude:

    python3 scripts/check_board.py board.kicad_pcb          # plain Python, reads only
    python3 scripts/test_tools.py                           # the tools' own tests

`scripts/lengthen_corners.py` needs KiCad's Python. The rules and method are in `SKILL.md`, what past boards taught is in
`references/lessons.md`. How to extend the skill: `SKILL.md`, section 8.
