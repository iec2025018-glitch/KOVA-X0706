# 59. Brackets, fork clearance, 555 motor mount, wheel support (31 Dec)

From the URDF/CAD meshes only. The rover is not built; nothing here is printed, fitted or load tested.

## 1. Fork plate
- **Found:** the CAD plate is 13 mm above the ground from 18 mm behind to 109 mm ahead of the axle. The 37 mm 555 motor, also ahead of the wheel, would be about 26-28 mm above ground, and it had no collision shape at all. Removing or raising only the plate does not give a 40 mm clearance.
- **Tried and rejected:** turning the motor up around the wheel axle. It collides with the steer fork and shock body (3 mm at 10 deg, 16 mm at 20 deg).
- **Proposed:** cut the belt guard and motor face plate off 13 mm below the axle (27 mm clearance instead of 13). This is a CAD edit of the carrier, not done in Fusion.
- **Model:** new opt-in `fork_shape:=plate|full|trim` (env `MASQILLER_FORK_SHAPE`), default `plate`. The default URDF output is byte-identical to before. `full` adds the motor housing to the collision model.

## 2. Sensor brackets (new: tools/make_parts.py, meshes/cad_new/)
- **Why:** IMU plate, LiDAR, camera yoke, rear camera and cliff ToF had no support in the CAD. The camera cradle already sits on the yoke, so it needs none.
- **Checked against the meshes:** no overlap with the parts around them; 0 % of camera, rear camera, cliff and obstacle ToF view blocked. The two LiDAR tubes (az +-135 deg) block 8.3 % of its rays within 30 deg of level; the rails 3.3 % steeply downward.
- **Not done:** most screw holes (board and L2 hole patterns unknown), vibration frequencies, grommet choice.

## 3. Drive motor length and mount
- **Source:** TT Motor GM37-555PM sheet (https://www.ttmotor.com/uploads/GM37-555PM.pdf): 37 mm dia, body 21.5 + 57 = 78.5 mm at 1:19, without encoder; shaft 7 mm off centre.
- **Found:** the CAD shaft offset and gearbox fit. The motor bore is 33.6 mm (saddle) and 36 mm (rear cover): **the 37 mm motor does not go in.** The CAD space ends 80 mm behind the face, enough for the bare motor, not for an encoder board.
- **New:** `motor555_strap`, `motor555_saddle_reference`, `motor555_rear_cup` (to 99 mm behind the face; encoder length assumed). The carrier's lower saddle must be bored to 37.5 mm and the strap screws moved from +-19 to +-24 mm.
- **Also from the sheet:** allowed momentary gearbox torque 1.47 N m, stall 1.89 N m, so the 6.5 A current limit (about 1.43 N m) is needed to protect the gearbox.

## 4. Wheel support
- **Found:** the wheel does not hang on the motor shaft. It has its own 8 mm axle in two 22 mm bearings, one each side (21.5 and 43.5 mm from the wheel centre); the motor drives it through a belt 82 mm away. No new part.
- **Loads [calculated]:** 40 N per wheel gives 27 / 13 N on the bearings (81 / 40 N at 3x impact). Belt pull on a 6.4 mm radius pulley: 41 N at rated torque, 224 N at 6.5 A, 297 N at stall; at 224 N the outer bearing takes about 264 N and the axle about 50 MPa. Bearings and axle are fine; **the narrow belt and small pulley are the doubt**: check them against the Gates GT2 design guide (no figure found online).
- A test leg built differently from the CAD (wheel on the motor shaft) is not covered by this.

## 5. Kerb drive test (sim)
Scripted 0.25 m/s for 6 s, lift 0; 1.42 m means both axles got over.

| Kerb | plate (default) | full (with motor) | trim (proposed) |
|---|---|---|---|
| 10 mm | over (1.424 m) | over (1.427 m) | not run |
| 20 mm | stops (0.377 m) | stops (0.352 m) | **over (1.408 m)** |

One run each. 25 and 40 mm were not run: the sim queue was busy with the other jobs. The scripted and RL climbs (which lift the wheels) were not rerun.
