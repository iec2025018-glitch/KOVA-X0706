# 50: Path planning test in new arenas (no code or default changes)

- **Why:** user asked whether planning works and carries over to other arenas.
- **Added:** tests/masqiller_tests/planning_arena/ (new arena generator, test script, runner, results, REPORT.md).
- **Changed defaults:** none.
- **Found:** plans without a stored map; maze 4/4; goals beyond ~10 m rejected; 0.62 m gap failed with and without
  resizing; planner and resizing are not coordinated.
