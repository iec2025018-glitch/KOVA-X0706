# Longer corner lift: 160 mm instead of 80 mm

**Why:** when a rear wheel has to go up, the opposite front wheel already stands on the kerb. With 80 mm lifts there is then too little travel
left to lean the body. Rule from the tests: lift travel = kerb height + 80 to 100 mm.

**Design:** two 12 mm hollow rods in linear bushes and one T8 screw with a 4 mm lead, driven by a belt from the same size of motor (NEMA17).
160 mm is the longest one-piece lift that fits under the hexagon arm (86 mm of free height above today's carriage).

| Check (calculated) | Result |
|---|---|
| Parts overlap at 0, 80 and 160 mm | none |
| Rod bending, 60 N sideways, lift fully out | 73 MPa (yield about 1000) |
| Sideways flex in that case | 0.7 mm |
| Screw buckling margin | 32 times |
| Motor torque needed / typical at 300 rpm | 0.13 / about 0.3 N m |
| Lift speed at 300 rpm | 20 mm/s (today 12) |
| Extra moving weight per corner | 0.11 kg |

**Not done:** this is a concept, not a drawing for the workshop. The holes for the arm and the steering part must be matched to the original CAD.
The guide block is solid aluminium here and should be pocketed or printed. Nothing was built or tested on a bench.

- `long_lift.py <out folder> [travel mm]` makes everything again for any travel.
- `parts/`: STEP and STL per part, the assembly up and down, `long_lift_half.svg` (picture), `checks.json`.
