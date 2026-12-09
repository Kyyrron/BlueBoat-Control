---
paths:
  - "blueboat_control/src/*.py"
  - "blueboat_control/src/robot_interaction/**"
  - "blueboat_control/src/_custom_libraries/path_*.py"
  - "blueboat_interfaces/**"
  - "blueboat_control/launch/**"
---
# The authoritative interface: nodes, topics, MAVROS boundary, services, operator CLI (§2)

**Read `.claude/interface.md` before relying on or changing anything this rule's paths cover**: it is the detail
that this repository's `.claude/CLAUDE.md` summarises. Not imported here: an `@` import in a path-scoped rule
loads its file into every session whatever the paths say (observed 2026-12-06).
