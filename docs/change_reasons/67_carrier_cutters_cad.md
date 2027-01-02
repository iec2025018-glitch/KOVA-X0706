# 67. Carrier cutter solids: fork plate cut and 555 motor bore (2 Jan 2027)

- **Why:** changes 59/65 need two carrier edits that were only described in words. No Fusion or boolean CAD library
  here, so the carrier is not edited: new solids to subtract (`tools/make_cutters.py`, `meshes/cad_new/cutter_*.stl`).
- **Found on checking the carrier mesh:** cutting only the side plate region leaves material 22.5 mm below the axle
  (17.5 mm clearance, not the 27 mm the sim assumes), and the cut removes the two lower cover screws (z -17). The
  cutter spans the full width; new screw positions still need designing.
- **Not checked:** strength after the cut, assembly, belt path. Nothing built.
