# Yosemite add-ons: how extra real-world detail plugs into the world

`fetch_yosemite_terrain.py` builds the base world (lidar terrain, NAIP texture, per-material
collision, trees, boulders). Extra detail lives in **add-on folders**, so several people/agents can
work at once without touching the generator.

## Contract

An add-on is a folder `models/yosemite_real/<addon_name>/` containing:

| File | Purpose |
|---|---|
| `world_fragment.sdf` | SDF spliced verbatim into `<world>` (models, lights, plugins). If its **first line** is `<!-- replaces: yosemite_trees, yosemite_boulders -->` those built-in models are dropped. |
| `terrainzones_params.xml` | optional: extra child elements spliced inside the `swerve_sim_env::TerrainZones` plugin block |
| `meshes/`, `materials/textures/` | assets, referenced as `model://<addon_name>/...` |
| `model.config` | minimal model.config (name + description) |
| `ATTRIBUTION.md` | source, author and licence of every downloaded asset (CC0 / CC-BY / public domain only) |
| a generator script | lives in `scripts/yosemite_real/<addon>.py`, regenerates the folder from `data/yosemite_real` |

After changing an add-on run `./fetch_yosemite_terrain.py --stage world` (< 1 s): it rewrites
`worlds/yosemite_real/yosemite.sdf` with all fragments. Never edit `yosemite.sdf` by hand.
With `colcon build --symlink-install` new files in an existing folder still need one
`colcon build --packages-select swerve_sim_env` so the install tree gets the symlinks.

## Inputs (read-only)

`data/yosemite_real/` (row 0 = north edge, column 0 = west edge):

| File | Content |
|---|---|
| `dem_core.npy` | 1200x1200 float32, USGS 3DEP 1 m lidar DTM, metres NAVD88 |
| `naip_core.npy` | 2400x2400x4 uint8, NAIP 2022-08-06 R,G,B,NIR at 0.5 m |
| `classes.npy` | 1200x1200 uint8 surface class ids (see `MATERIALS` in the generator) |
| `water.npy`, `hand.npy` | river mask; height above nearest river water (m) |
| `objects.json` | `trees`: col,row (1 m pixel coords), r (crown radius m), h (height m), kind; `boulders`: col,row,r,h |
| `world_build.json` | `z0`, `spawns`, `zone_meta` (origin_x, origin_y, res, width, height), weather |

World coordinates of pixel (row, col) at 1 m: `X = origin_x + col`, `Y = origin_y - row`;
ground height in world z: `models/yosemite_real/yosemite_terrain/zones/ground_z.f32` (float32,
same grid; this is the visual surface incl. the carved river bed; soft classes have their
collision surface `sink` metres lower).

Helpers: `sys.path.insert(0, scripts/yosemite_real); import fetch_yosemite_terrain as F` gives
`F.MATERIALS, F.MAT, F.mat(i), F.surface_xml(m), F.pbr(albedo, normal, rough), F.mesh(uri),
F.write_obj, F.write_mtl, F.icosphere, F.vertex_normals, F.gblur, F.value_noise, F.tile_of,
F.MODELS, F.RAW` (importing has no side effects).

## Budgets (the world must stay real-time)

* The robot renders a camera and two GPU lidars every frame, so visual load lowers RTF.
  With the robot, idle RTF must stay **>= 0.95** (baseline 1.00).
* Merge geometry per 300 m tile (`F.tile_of`): at most ~20 visuals per tile per add-on.
* Physics cost grows with the number of collision **shapes**, not triangles: merge each
  add-on's static collisions into a few meshes. Foliage/grass: no collision.
* Total added visual triangles: keep under ~3 M; use LOD-like density (dense near the
  drivable centre, sparse far away) where it helps.

## Running simulations (the laptop rebooted twice under load)

Only one heavy job (gz sim, render, big build) at a time across all workers:

```bash
flock ~/swerve_metrics/.heavy.lock ros2 run swerve_sim_env test_yosemite.sh meadow 0.6 10.0
flock ~/swerve_metrics/.heavy.lock python3 scripts/yosemite_real/render_yosemite.py <outdir> [views]
```

`test_yosemite.sh` uses its own ROS domain / Gazebo partition (set `TEST_DOMAIN` to pick another)
and kills only its own process group. Never use `pkill -f` / `killall`.

## Add-on: `yosemite_effects` (dust, moisture, wind, water, soil)

The generator is `addon_effects.py`. It writes `models/yosemite_real/yosemite_effects/`. Its
`README.md` there documents every formula and constant.

**What it writes**

- **Rasters** in `zones/`, u8 on the class grid:
  - `moisture.u8`: gravimetric moisture in % × 4;
  - `dust.u8`: dust potential;
  - `splash.u8`: mud/water spray potential;
  - `water_mm.u8`: standing-water depth in mm.
  - These come from classes, `hand.npy`, `dem_core.npy`, NAIP and the ERA5 soil moisture,
    temperature and RH.
- **Puddle meshes** (`meshes/puddles_*.obj`): lidar depressions in `wet_marsh`, visual only.
- **Particle sprites and colour ramps** (`materials/textures/yos_*`).
- **`terrainzones_params.xml`**, spliced into the TerrainZones plugin:
  - Bekker `<soil>` rows;
  - the map paths;
  - `<veg_map>` (optional);
  - the `<dust>`, `<splash>` and `<ambient_dust>` emitter settings.
- **`world_fragment.sdf`**: the puddle model and the ParticleEmitter system. That system only
  serves `/world/<w>/particle_emitters` and the per-emitter command topics.

**Run-time work** (`src/yosemite_real/terrain_zones.cc`) creates every emitter while running:

- per wheel, a dust emitter and a mud emitter, parented to `*_steer`;
- one world emitter for wind-blown dust.

It drives them through `components::ParticleEmitterCmd`. If you add emitters elsewhere, remember
the lidar quirk: gz-rendering uses the first particle system in a lidar's view for scatter ratio
and noise.

**Vegetation hook:** TerrainZones reads `model://yosemite_vegetation/veg_density.u8` (1200×1200
u8, 0–255 stem density) if it exists, and logs a warning and skips it otherwise. Regenerate
nothing when it appears: just rebuild so it is installed.

**New gz topics** (strings): `/terrain/wheels` and `/terrain/effects`. `/terrain/surface` keeps its
old format. The bridge lines are in the add-on README.

## Add-on: `yosemite_rocks` + `yosemite_ground_detail` (`addon_rocks.py`)

```bash
scripts/yosemite_real/addon_rocks.py            # fetch Poly Haven sources (cached) + build both folders (~1.5 min)
scripts/yosemite_real/addon_rocks.py --stats    # placement counts only
./fetch_yosemite_terrain.py --stage world && colcon build --packages-select swerve_sim_env
```

Sources (all **CC0**, Poly Haven) are downloaded once into `data/yosemite_real/addon_rocks_src/`
(parsed as data: glTF JSON + binary buffers + JPEGs). Decimated prototypes are cached there in
`protos_cache.npz` (`--rebuild-protos` to redo).

**`yosemite_rocks`** (first line `<!-- replaces: yosemite_boulders -->`):

- *Geometry*: 8 photogrammetry scans (4 boulders, 4 multi-stone sets split into 18 single stones),
  each decimated in numpy by quadric half-edge collapse that keeps the UV charts intact, to
  2000 / 400 / 80 / 24 / 12 triangles. AO is baked into the photo albedo, the colour is moved to
  warm-grey granite (luminance of granite faces, chroma from sunlit bare granite in NAIP), the
  photographed grain, cracks and lichen stay. Two atlases: `rocks_big_*` (4096², boulders) and
  `rocks_small_*` (2048², stones), albedo JPEG + OpenGL normal PNG.
- *Placement*: every lidar boulder of `objects.json` (wide, low bumps become piles of 2-6 scans)
  scaled to its footprint `r` and height `h`, 20-30 % buried on a ring-fitted ground plane; talus
  0.1-0.8 m (power law, α 1.8) on granite 15-40° (+ thinner on the 8-15° toe), density x NAIP
  bright speckle; cobbles 5-25 cm on `riverbed` and the river edge of `sand_bank`; gravel 2-6 cm on
  `dirt_trail`. Small rocks thin out with distance to the nearest spawn (smallest kept size grows,
  none beyond 450 m talus / 150 m cobbles / 250 m gravel); the visual level is picked from angular
  size seen from the nearest spawn. 2 m around each spawn is kept free of colliding rocks.
- *Visuals*: per 300 m tile at most 4 (`rocks_big`, `rocks_small`, `rocks_small_ns` = no shadow
  gravel, `rocks_wet` = darker, glossy cobbles under water).
- *Collision*: two merged meshes, `rocks_collision_granite.obj` (granite surface) and
  `rocks_collision_riverbed.obj` (mu 0.3); every rock >= 4 cm, using the 80/24/12-triangle levels.
  Gravel < 4 cm is visual only. Collision OBJs carry vertex normals (dartsim needs them).

**`yosemite_ground_detail`** (no fragment; for the terrain bake): `ground_detail.json` maps each
class to `albedo` / `normal` (OpenGL) / `roughness` (2048² paths relative to the folder),
`tile_metres` (real size of one repeat), `mean_srgb` and source. Classes: dry_meadow
(withered_grass), wet_marsh (brown_mud_leaves_01), granite (rock_2), sand_bank (coast_sand_03),
forest_duff (forrest_ground_03, pine needles), dirt_trail (dry_ground_rocks), asphalt (asphalt_02),
riverbed (ganges_river_pebbles).

**`yosemite_vegetation`** (first line `<!-- replaces: yosemite_trees -->`;
`python3 -I scripts/yosemite_real/addon_vegetation.py [--offline]`, ~2 min; downloads cached in
`~/.cache/swerve_sim_env/yosemite_veg_dl` or `$YOS_VEG_DL`, all CC0, see its `ATTRIBUTION.md`):

- *Atlases* (alpha-tested RGBA PNG, colour bled into transparent texels): `foliage_trees.png`
  (ponderosa branch card built from ambientCG PineNeedles001 fascicles, incense-cedar spray card
  from LeafSet019, black-oak leaf cluster from LeafSet016), `crown_core.jpg` (opaque needle mass
  for the inner crown hull), `shrubs.png` (manzanita / deer brush / willow / western azalea from
  Poly Haven shrub_02/03/04 leaves), `ground_cover.png` (dry and greener August grass from
  Foliage001/002/006 + grass_medium_02, sedge, 3 bracken fronds from fern_02), `wetland.png`
  (cattail Typha: strap blades + seed spikes cut from a bark photo; soft rush Juncus), barks
  (pine_bark, japanese_cedar_bark, jolcham_oak_bark_01 + normal maps).
- *Trees*: same positions/kind/h/r as `objects.json`; textured trunks; 4-5 branch-spray cards per
  whorl (+ crossed cards within 380 m) and a 7-sided crown-core spindle. Trunk collision is the
  built-in `model://yosemite_trees/meshes/trunks_collision.obj` (bark surface), nothing else collides.
- *Shrubs*: NAIP 0.5 m blobs with NDVI > 0.24, NDVI 0.05 above the 5 m background, textured, not
  dark conifer crown and not within a detected crown; species by context (river margin -> willow /
  azalea, granite or slope > 14 deg -> manzanita, forest floor 70 % deer brush, open 50/50).
- *Ground cover*: Poisson-scattered star tufts (both windings, up-facing normals, no shadows):
  dry grass on `dry_meadow` (density/height/greenness from NDVI), sparse on open forest floor and
  sand; sedges on `wet_marsh`; bracken patches under semi-open canopy. Wetland (reads
  `yosemite_effects/zones/water_mm.u8` at build time): open water >= 25 mm stays clear, cattails in
  shallower water and 2 m around pools (densest at the open-water edge), soft rush 2-6 m out.
  Density falls from 1.0 (< 150 m from centre/spawns) to 0.05 (> 300 m).
- *Materials*: SDF PBR `albedo_map` with an alpha channel is alpha-tested by gz-sim (threshold 0.5);
  `<double_sided>true</double_sided>` on tree/shrub cards; grass/sedge/fern/wetland cards are
  one-sided with explicit reversed faces so both sides keep the up-facing normal (double_sided
  would flip the normal on back faces and turn them black).
- *Visuals*: per 300 m tile <= 9 (`foliage`, `crown`, `bark_pine|cedar|oak`, `shrubs`, `ground`,
  `wetland`); see `build_info.json` for counts and triangles per tile/material.
- *`veg_density.u8` / `veg_density.json`*: 1 m uint8 raster on the `classes.u8` grid, 0..255 =
  stems/brush to push through (0 bare/open water, ~20-70 grass, 70-100 bracken, 85-145 sedge,
  135 rush, 195 cattail, 175-255 woody shrubs). Independent of the visual LOD. GPU lidars and
  cameras now see grass, cattails and shrubs (no collision).
