# Is an 80 mm kerb climbable?

**Result: not with any controller in the kit.** The scripted controller climbed 0 of 100 at 60, 70 and 80 mm, and so did both
CPU policies. The limit is far lower: success falls away between 20 and 40 mm. Training the current policy setup for
80 mm is not worth starting.

Success out of 100 episodes per cell (seed 777, robot tilt limit off):

| Kerb | Scripted | `mt` | `mt_fixtip` |
|---|---|---|---|
| 20 mm (control) | 20 | 58 | not run |
| 30 mm (control) | 0 | 22 | not run |
| 40 mm | 0 | 1 | 0 |
| 50 mm | 0 | 0 | 0 |
| 60 mm | 0 | 0 | 0 |
| 70 mm | 0 | 0 | 0 |
| 80 mm | 0 | 0 | 0 |

- 0 of 100 means a true rate of at most about 4 % (95 % Wilson interval).
- Every success used the GM37-555 motor class (67 of the 100 episodes). The 330 and 107 rpm motors never climbed any
  kerb, not even 20 mm.
- The control rows show the test can produce successes, so the zeros are not a broken setup.

## What this changes

1. **The "steps" score is not a kerb score.** The final report gives 72-76 % on "steps / kerbs", but that task mixes in
   loose rocks and Yosemite ground. On a plain full-width kerb the same policy manages 58 % at 20 mm and 1 % at 40 mm.
2. **MuJoCo and the full Gazebo runs do not really disagree about `mt`; they test different things.** *(Corrected 26 December. An earlier version said `mt` climbed 40 and 60 mm
   in 4 of 4 Gazebo runs.)* Those runs count distance along the lane, and the kerbs there are 1.6 m wide blocks that can also be passed at the side. In the four videos `mt` drives onto
   the 40 mm block in 3 and clearly gets onto the 60 mm block in 1. The runs also start at the kerb with good grip. With that setup `mt` passes 40 mm in 57 of 200 MuJoCo tries instead
   of 11 of 200. Details: `mt_kerb_gap/`.

## What it does not show

It does not prove the robot can never climb 80 mm. Only the scripted controller and the two CPU policies were tested.

## Method

`tilt28/run_jobs.py --set kerb` and `tilt28/kerb_control.py`: one kerb across the full width, 0.45-0.70 m ahead, fixed
height, no rocks, no Yosemite patches. Grip, motor, battery and delays are randomised as in the normal eval.
One episode per scenario, 30 s limit, goal at 2.0 m. Rows are in `episodes/`.
