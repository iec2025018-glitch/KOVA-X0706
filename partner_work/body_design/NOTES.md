# Search for a better body

**Result: the longer lift is what helps. Changing the wheel size and wheelbase did not give a clear gain.**

`climb_design.py` tried 40 bodies (4 rounds of 10) on 60, 80 and 100 mm kerbs with the sensor-only climb. It changed the wheel radius (30 to 55 mm), the wheelbase (240
to 360 mm) and the lift travel (90 to 220 mm). Final check on new robots, 20 per kerb:

| Body | Wheel radius | Wheelbase | Lift | 60 mm | 80 mm | 100 mm |
|---|---|---|---|---|---|---|
| today | 40 mm | 281 mm | 80 mm | 6 | 0 | 0 |
| today with longer lifts | 40 mm | 281 mm | 160 mm | 19 | 15 | 0 |
| found by the search | 35 mm | 296 mm | 155 mm | 16 | 20 | 0 |

Over all kerbs the last two climb 34 and 36 of 60, which is no clear difference. So keep the body and change the lift (`../long_lift_cad/`).

- The score has a small cost for bigger bodies and for lifts over 160 mm. It has no energy term: the simulator's lift power counts vibration as movement, so its
  energy values are too high.
- Not checked: room for the wheel in the CAD, arm bending, cost.
- The search ran before a fix to the kerb finder in `climb_core.py`; the final check ran after it.
- `design_search.py` is the first search (normal driving, 108 bodies). It found no clear winner either, and its energy values should not be used.
