# Notes for Claude Code

## Reference library (optional)
If ../rm-knowledge/docs/rm-ref/ exists, it's a private RoboMaster reference
(CricketGaming21/rm-knowledge). Before firmware changes:
- read 00-index.md and the relevant note in notes/
- check DARKSTD-RECHECK.md for known bugs in this code
- treat each note's "DarkSTD mapping" as possibly stale; this repo is the source
  of truth
- take protocol and rule values from the official PDFs (Referee Serial Port
  Protocol V1.9.0, RMUC 2025 V2.0.0), not the notes
If that folder doesn't exist, ignore this section.

## Todos and bugs
- Todos 3-8 in darkstd/Core: write the code when asked (the old "explain, don't
  write full solutions" rule is removed).
- Bugs outside the todos: flag, don't fix. List each under "Flagged, not fixed"
  in your report (file:line, what's wrong, why it matters, suggested fix). Mark
  decides with Tanush.
