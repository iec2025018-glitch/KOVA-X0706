# swerve_sim_env

ROS 2 Lyrical + Gazebo Sim 10 (Jetty) worlds for the swerve rig (`swerve_test_rig`), in two
strictly separated suites that share only the launch file:

| Suite | Worlds | Folders |
|---|---|---|
| **A: yosemite_real** | `yosemite`: 1:1 Yosemite Valley from USGS lidar + NAIP imagery | `*/yosemite_real/`, `cmake/yosemite_real.cmake` |
| **B: roboterrain** | `rt_maze`, `rt_inspection`, `rt_rubicon`, `rt_island`: ported from [RoboTerrain](https://github.com/jackvice/RoboTerrain) | `*/roboterrain/`, `cmake/roboterrain.cmake`, [README_roboterrain.md](README_roboterrain.md) |

The launch file puts only the chosen suite's `models/<suite>` folder on `GZ_SIM_RESOURCE_PATH`,
so a world can never load the other suite's assets.

## Quick start

```bash
~/ros2_ws/src/swerve_sim_env/setup_and_build.sh     # apt deps, build, self-check
source ~/ros2_ws/install/setup.bash
ros2 launch swerve_sim_env sim.launch.py world:=yosemite               # default start: dry meadow
ros2 launch swerve_sim_env sim.launch.py world:=yosemite spawn:=marsh  # meadow marsh sand forest trail road talus
ros2 launch swerve_sim_env sim.launch.py world:=rt_rubicon             # rt_maze rt_inspection rt_rubicon rt_island
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Launch arguments: `world`, `spawn`, `gui` (true), `robot` (true), `nvidia` (auto), `wind_on_robot`
(true), `metrics` (false; starts the RoboTerrain metrics collector), `x y z yaw` (override the start pose).

## Directory layout

```
swerve_sim_env/
├── launch/sim.launch.py                 shared: world:=yosemite | rt_maze | rt_inspection | rt_rubicon | rt_island
├── setup_and_build.sh                   shared
├── CMakeLists.txt  package.xml          shared (each suite installs itself via cmake/<suite>.cmake)
├── cmake/        yosemite_real.cmake   roboterrain.cmake
├── worlds/       yosemite_real/yosemite.sdf
│                 roboterrain/rt_{maze,inspection,rubicon,island}.sdf
├── models/       yosemite_real/{yosemite_terrain,yosemite_backdrop,yosemite_trees,yosemite_boulders,yosemite_water}
│                 roboterrain/{rubicon,null_island,coast_water,inspection,actor}
├── config/       yosemite_real/{worlds.yaml,surfaces.yaml,bridge.yaml}
│                 roboterrain/{worlds.yaml,bridge.yaml,metrics.yaml}
├── scripts/      yosemite_real/{fetch_yosemite_terrain.py,yosemite_drive_test.py,test_yosemite.sh,render_yosemite.py}
│                 roboterrain/rt_metrics_collector.py
├── src/          yosemite_real/terrain_zones.cc          (gz-sim system: soft-soil forces + surface ground truth)
│                 roboterrain/actor_pose_publisher.cc     (gz-sim system: port of RoboTerrain actor_pos_publisher)
├── media/        yosemite_real/*.png   roboterrain/*.png
├── data/yosemite_real/                  download cache for the generator (not installed)
└── third_party/roboterrain/             upstream licences
```

---

## Suite A: 1:1 Yosemite Valley (`world:=yosemite`)

**Where:** Yosemite Valley floor around 37.7430 N, 119.5930 W. The area covers Cook's and Leidig
meadows, the Merced River and Sentinel Bridge, Southside and Northside Drive, and the forested
granite talus below Sentinel Rock.

### Extent

| Part | Size | Resolution | Collision |
|---|---|---|---|
| Drivable core | 1200 × 1200 m | 1 m | full, one mesh per surface material |
| Visual backdrop | 12 × 7 km, El Capitan to Half Dome | 10 m | only a 250 m ring around the core |

The world origin is the core centre (37.741662, −119.592386). X points east and Y north along the
UTM 11N grid. z = 0 is 1203 m NAVD88. `spherical_coordinates` is set, so NavSat sensors report real
latitude and longitude.

### Data pipeline: `scripts/yosemite_real/fetch_yosemite_terrain.py`

It needs only numpy, Pillow and OpenCV, and runs in four stages (`--stage fetch|classify|build|preview`).

1. **fetch:** downloads the following and caches it in `data/yosemite_real/`.
   - **Elevation:** USGS 3DEP 1 m lidar DTM through the TNM ImageServer.
   - **Imagery:** USDA NAIP 4-band (R, G, B, near-infrared) orthoimagery at 0.5 m (native 0.6 m).
     The core is a single acquisition from 2022-08-06. The backdrop mixes four acquisition dates,
     and its tile seams are colour-balanced.
   - **Weather:** ERA5-Land for August 2022 via Open-Meteo, with wind, pressure and precipitation
     from ERA5 because ERA5-Land has no values at this grid cell.
2. **classify:** assigns one surface class per metre, using these inputs:
   - NDVI (vegetation), NDWI (water) and brightness, saturation and texture from NAIP.
   - Slope and height above the river from the lidar.
   - A cast-shadow mask for Sentinel Rock's shadow, where terrain decides the class instead of colour.

   It also finds objects:
   - **Trees:** 7,533, at crown centres detected in the 0.5 m imagery. Species are ponderosa pine,
     incense cedar and black oak. Height comes from crown radius.
   - **Boulders:** 1,353, at compact bumps in the lidar more than 0.45 m above the 3 m-smoothed ground.
3. **build:** writes the Gazebo assets.
   - **Terrain visuals:** 16 tiles of 300 m with a 0.2 m baked albedo (NAIP plus per-class detail)
     and a normal map. Sentinel Rock's baked shadow is lifted out, because Gazebo draws its own shadows.
   - **Near ground (central 400 m x 400 m, all spawns):** per-surface meshes on a 0.5 m lattice that
     tile real photo-scanned ground textures from `yosemite_ground_detail` (Poly Haven, CC0) at about
     2 mm/px, with albedo, normal and roughness maps. Boundaries follow the class map, softened with
     noise. Each surface has 3 brightness variants matched to NAIP, with rotated UVs to break the
     repeat. Mud and riverbed keep their own hue. 82 visuals, 1.28 M triangles.
   - **Distance:** a 12 x 7 km backdrop at 1.5 m/px in 6 textured tiles, plus a 40 x 40 km horizon
     (60 m DEM, 20 m NAIP) with Earth curvature. The GUI far clip is 40 km.
   - **Collision:** one adaptive mesh per material (2.27 M triangles, within 2 cm of the lidar).
   - **River:** the bed is carved 0.1–0.75 m below the hydro-flattened water surface, with a
     transparent water surface on top.
   - **Trees and boulders:** merged visuals and merged collisions.
   - **Other outputs:** the zone rasters for TerrainZones, `yosemite.sdf`, and the configs.
4. **preview:** writes `media/yosemite_real/yosemite_data_panels.png` and `yosemite_backdrop_satellite.jpg`.

### Surface physics

| Class | Area | mu | slip | sink | Resistance per wheel at 0.6 m/s (measured) |
|---|---|---|---|---|---|
| wet_marsh (swamp / wet meadow) | 2.1 % | 0.20 | 0.40 | 2.5 cm | **20.8 N** |
| sand_bank (riverbank sand / gravel bar) | 0.7 % | 0.45 | 0.15 | 1.2 cm | 10.0 N |
| forest_duff (wet forest floor) | 52.8 % | 0.35 | 0.10 | 0.8 cm | 6.4 N |
| dry_meadow (August grass) | 15.5 % | 0.60 | 0.05 | 0.4 cm | 3.6 N |
| dirt_trail | 3.8 % | 0.55 | 0.06 | 0.2 cm | 2.6 N |
| asphalt (roads, paved bike path) | 0.7 % | 0.85 | 0 | 0 | 0.5 N |
| granite (slabs, talus, cliffs, boulders) | 21.7 % | 0.95 | 0 | 0 | small |
| riverbed (under water) | 2.9 % | 0.30 | 0.30 | 2.0 cm | 40 N/(m/s) viscous drag |

How the physics is actually produced (the honest version):

- **Friction and slip:** `mu`, `mu2`, `slip1` and `slip2` are applied by gz-physics DART. The
  effective mu is the minimum of the two surfaces, and the rig's tyres are 1.2, so the ground decides.
- **Stiffness and damping:** the requested `kp`/`kd`/`soft_cfm`/`soft_erp` values are written into
  every collision. Gazebo Sim 10 has **no ODE physics engine** (only DART, Bullet and TPE), and none
  of those read them, so softness comes from two mechanisms that do work:
  - **Sinking:** soft classes have their collision surface 0.4–2.5 cm below the visual surface,
    so the wheels visibly sink.
  - **`TerrainZones` system plugin** (`src/yosemite_real/terrain_zones.cc`): for each grounded
    wheel it reads the surface class under the wheel and applies rolling resistance (`crr`), mud
    drag (`c_visc`) and vertical sponge damping (`c_vert`). It publishes the surface and the
    resistive force on each wheel on `/terrain/surface` (bridged to ROS), e.g.
    `fl_wheel=wet_marsh:20.8;…`, which also serves as ground truth for terrain classification.
- **Wind:** `gz::sim::systems::WindEffects` with the ERA5 August afternoon wind of 2.75 m/s from
  246°. That is the real up-valley afternoon wind.
  - **Gusts:** 9.4 m/s, modelled with sine plus Gaussian noise on magnitude and direction.
  - **Force scale:** the launch enables wind on the chassis. The force factor is set so the push
    matches 0.5 ρ C<sub>d</sub> A v² at gust speed.
- **Atmosphere and sun:** the atmosphere uses the real ERA5 values (30.6 °C, 25 % RH, 886 hPa).
  The sun is placed at its true position for the imagery date at 15:00 PDT.
- **Not modelled:** Gazebo has no humidity model, so moisture enters only through friction, slip,
  sink and drag. Water gives drag but no buoyancy.

### Speed (headless, RTX 3050 laptop, robot with 2 GPU lidars + camera)

The world uses a 0.002 s step at 500 Hz. The 10 s drive tests ran at 0.6 m/s:

| Start | RTF idle | RTF driving | Distance | Speed | Slip | Max roll / pitch |
|---|---|---|---|---|---|---|
| road (asphalt) | 1.00 | 1.00 | 5.56 m | 0.55 m/s | 9 % | 1.6° / 6.0° |
| talus (granite, scanned rocks) | 1.00 | 1.00 | 5.65 m | 0.56 m/s | 7 % | 27° / 34° |
| meadow | 1.00 | 1.00 | 4.49 m | 0.44 m/s | 26 % | 2.0° / 5.0° |
| sand | 1.00 | 1.00 | 4.47 m | 0.44 m/s | 27 % | 10° / 9° |
| forest duff | 1.00 | 1.00 | 3.63 m | 0.36 m/s | 40 % | 5.9° / 5.2° |
| marsh (bogs) | 1.00 | 1.00 | 1.50 m | 0.15 m/s | 75 % | 4.0° / 6.8° |

These are the final numbers (2026-12-10) with every add-on loaded: photo near ground, scanned rocks,
vegetation, swamp water, dust and mud emitters, and Bekker-Wong / Janosi terramechanics in TerrainZones.
Soft soils now limit traction: wheel thrust is capped at the Janosi shear limit H(s), and compaction
resistance comes from Bekker sinkage. Soil parameters and calibration are in
`models/yosemite_real/yosemite_effects/README.md`. Per-wheel soil state is published on `/terrain/wheels`
(bridged to ROS). Run `ros2 run swerve_sim_env assess_yosemite.py` against a running sim for a full
terrain and contact report.

Things that keep it fast:
- One merged static collision mesh per material, one for all trunks and one for all boulders.
  DART cost grows with the number of shapes, not triangles.
- Foliage has no collision.
- Trunks are 6-sided prisms and boulders are 80-triangle hulls.

### Tools

```bash
ros2 run swerve_sim_env test_yosemite.sh marsh 0.6 10.0        # headless spawn + RTF + drive JSON (own ROS domain)
ros2 run swerve_sim_env yosemite_drive_test.py                 # against a running sim
python3 scripts/yosemite_real/render_yosemite.py [outdir]      # headless screenshots
./scripts/yosemite_real/fetch_yosemite_terrain.py --stage build   # regenerate from the cache
```

### Limits

- **Trees:** tree heights come from crown size (allometry), because 3DEP does not serve a
  canopy-height model. Positions and crown sizes come from the imagery. A few buildings near the
  NW corner are flat texture.
- **Ground texture:** photo textures at about 2 mm/px only inside the central 400 m. Beyond that the
  ground is the 0.2 m NAIP bake. Photo textures repeat every 1.3-4 m, which is visible from above.
- **Ground truth for classes:** surface classes come from spectra and terrain, not field data.
  Check them against `media/yosemite_real/yosemite_data_panels.png`.

### Data credits

- **USGS 3DEP and NAIP** (USDA FSA, via USGS The National Map): public domain.
- **ERA5 / ERA5-Land** (Copernicus Climate Change Service / ECMWF), via Open-Meteo: CC-BY 4.0.

---

## Suite B: RoboTerrain

See [README_roboterrain.md](README_roboterrain.md).

| World | RTF | Notes |
|---|---|---|
| `rt_maze` | 0.99 | none |
| `rt_inspection` | 0.99 | 3 walking actors |
| `rt_rubicon` | 0.88–0.98 | heaviest: about 240 colliders and a 189 MB mesh |
| `rt_island` | 0.99 | 3 walking actors |
