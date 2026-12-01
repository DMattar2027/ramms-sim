# Environment presets (RAMMP Gen1, MuJoCo)

Nine driving surfaces for the RAMMP Gen1 MuJoCo chair, each its own map under `/Game/Maps/Env/`:

| Map | Surface | Ground shape (lane) |
|---|---|---|
| `Map_Env_IndoorConcrete` | Smooth concrete | almost flat (±0.5 mm) |
| `Map_Env_IndoorWood` | Worn wooden floor | 14 cm boards, 3 mm seams |
| `Map_Env_IndoorCarpet` | Plush carpet | fine pile texture (±2 mm) |
| `Map_Env_Sidewalk` | Dirty sidewalk tiles | 60 cm slabs, 1 cm joints, slabs lifted up to 6 mm |
| `Map_Env_Asphalt` | Road asphalt | fine texture (±3 mm) |
| `Map_Env_DamagedAsphalt` | Damaged asphalt | broken surface, 8 potholes (to 3 cm deep) |
| `Map_Env_Cobblestone` | Cobblestone | domed 12 cm setts, 1.5 cm mortar joints |
| `Map_Env_Grass` | Lawn grass | gentle swales (±3 cm) |
| `Map_Env_Rubble` | Grass and rubble | rough ground with chatter and holes (to 6 cm) |

Every surface is a Fab Megascans material that is already in the repo (`Content/Fab/Megascans/Surfaces`); nothing is downloaded.

Each map is a copy of `Map_RammpGen1Curb_URL` (same game mode, MjManager, lights and curbs) with:
- the floor in the preset's material and friction,
- a **6 m x 2 m test lane** with the preset's ground shape, at y = -400 cm, the chair starting at its head facing it,
- the lane as both a static mesh (what you see, and what Chaos and sensor traces hit) and a MuJoCo heightfield (what the chair drives on),
- a label over the lane naming the environment.

## IMU

The chair (`BP_RammpGen1PoweredFront_Ramms`) has a 9-axis IMU (`URammsNineAxisIMUComponent`) on its chassis body, so the
control panel shows an **IMU** section in every environment: accelerometer (m/s²), gyroscope (deg/s), magnetometer (µT),
roll / pitch / heading. Its settings are `imu_defaults` in `environments.json`: 100 Hz with ICM-20948-like noise, the same
as the real logger in the RAMPPage repo (`S3Pro_ICM20948_Sender.ino`). The IMU settings are the same everywhere, so
differences between environments come from the ground.

## Open an environment
- Editor: Content Browser → `Content/Maps/Env/` → double-click a map → Play.
- Console while playing: `open Map_Env_Cobblestone`.
- Standalone: `UnrealEditor.exe Ramms.uproject /Game/Maps/Env/Map_Env_Cobblestone -game`.

## Change or add an environment
1. Edit `environments.json`: material path, `terrain` (type `cobbles`, `rough`, `noise`, `tiles` or `flat`, sizes in metres), `friction`.
2. `python Scripts/environments/make_environment_heights.py --preview` (needs numpy; writes `heights/*.bin` and `heights/preview.png`).
3. In the editor with PIE stopped: `python Scripts/editor_remote_exec.py --file Scripts/environments/make_environment_maps.py`
   (set `RAMMS_ENV_ONLY=Cobblestone` to rebuild one), or headless with `run_headless.py` (see its docstring).

## Known limit
`AMjHeightfieldActor` (unreal-robotics-lab plugin) has no friction setting, so on the **lane** the chair gets MuJoCo's
default friction (1, 0.005, 0.0001); the preset's friction applies to the floor around it. The lane's shape is what
drives the IMU differences. Giving the heightfield a friction property is a change to the plugin's own repo.
