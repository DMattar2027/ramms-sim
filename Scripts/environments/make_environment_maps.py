"""Environment maps for the RAMMP Gen1 MuJoCo chair, one per preset in environments.json (step 2 of 2).

Step 1, outside the editor:  python Scripts/environments/make_environment_heights.py
Step 2, inside the editor with PIE stopped:
    python Scripts/editor_remote_exec.py --file Scripts/environments/make_environment_maps.py
or headless:
    UnrealEditor-Cmd.exe Ramms.uproject -ExecutePythonScript="Scripts/environments/make_environment_maps.py" -unattended

For each preset this writes /Game/Maps/Env/Map_Env_<Name>: a copy of Map_RammpGen1Curb_URL (its MjManager, lights,
game mode and curbs) whose floor is the preset's surface, with a 6 m x 2 m test lane 4 m to the left of the curbs
(UE y = -400 cm), the PlayerStart at the head of the lane facing +X. The lane is a static mesh built from the
preset's heights (complex collision, so Chaos and traces see the bumps) and an AMjHeightfieldActor sampling it,
so the MuJoCo chair drives on the same surface -- as make_rammp_gen1_rough_map.py does for its strip.

It first makes sure the chair (BP_RammpGen1PoweredFront_Ramms) carries a 9-axis IMU on its chassis body, so every
environment shows the "IMU" section in the control panel; the IMU's settings come from environments.json.
"""

import json
import os
import struct
import array
import sys

import unreal

PROJECT = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
HERE = os.path.join(PROJECT, "Scripts", "environments")
sys.path.insert(0, os.path.join(PROJECT, "Scripts"))
from rammp_seat_pawn import add_component, find_component, setp  # noqa: E402

SRC_MAP = "/Game/Maps/Map_RammpGen1Curb_URL"
MAP_DIR = "/Game/Maps/Env"
MESH_DIR = "/Game/Maps/Env/Lanes"
PAWN = "/Game/Robots/RammpGen1/BP_RammpGen1PoweredFront_Ramms"
LANE_Y, LANE_X0 = -400.0, 100.0       # cm: lane centre line and near end
SKIRT = 15.0
UV_TILE_CM = 200.0                    # one material repeat per 2 m, as the Megascans surfaces are scanned

EAL = unreal.EditorAssetLibrary
ell = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
ues = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
SDS = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)


def log(msg):
    print("[environments] " + msg)


if ues.get_game_world() is not None:
    les.editor_request_end_play()
    raise RuntimeError("PIE was running -- stopped it; re-run this script")
for need in (SRC_MAP, PAWN):
    if not EAL.does_asset_exist(need):
        raise RuntimeError("missing %s: run the rammp_gen1_mujoco scripts first" % need)

with open(os.path.join(HERE, "environments.json"), encoding="utf-8") as f:
    CFG = json.load(f)
LANE_LEN = CFG["lane"]["length_m"] * 100.0
LANE_W = CFG["lane"]["width_m"] * 100.0
HF_RES = int(CFG["lane"]["heightfield_resolution"])
ONLY = os.environ.get("RAMMS_ENV_ONLY")  # build one preset: set RAMMS_ENV_ONLY=Cobblestone


# --- 1. the IMU on the chair ---------------------------------------------------------------------------------
def ensure_imu():
    bp = EAL.load_asset(PAWN)
    _, existing = find_component(bp, "IMU")
    imu = existing or add_component(bp, unreal.RammsNineAxisIMUComponent, "IMU", parent_var="chassis")
    d = CFG["imu_defaults"]
    # MuJoCo moves the chassis body by its transform, not by Chaos: the IMU differentiates position.
    setp(imu, use_physics_velocity=False, update_rate_hz=float(d["update_rate_hz"]),
         accel_noise_std_dev=float(d["accel_noise_std_dev_cm_s2"]), gyro_noise_std_dev=float(d["gyro_noise_std_dev_deg_s"]),
         mag_noise_std_dev=float(d["mag_noise_std_dev_ut"]), show_in_control_panel=True, panel_group="IMU")
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    if not EAL.save_loaded_asset(bp, False):
        raise RuntimeError("could not save %s" % PAWN)
    log("%s IMU on %s's chassis body" % ("updated the" if existing else "added a 9-axis", bp.get_name()))


# --- 2. one map per preset -----------------------------------------------------------------------------------
def read_heights(name):
    path = os.path.join(HERE, "heights", name + ".bin")
    if not os.path.exists(path):
        raise RuntimeError("missing %s: run make_environment_heights.py first" % path)
    with open(path, "rb") as fh:
        nrow, ncol = struct.unpack("<ii", fh.read(8))
        h = array.array("f")
        h.frombytes(fh.read())
    if len(h) != nrow * ncol:
        raise RuntimeError("%s: %d samples, expected %d" % (path, len(h), nrow * ncol))
    return nrow, ncol, h


def build_lane_mesh(name, nrow, ncol, h, material):
    """The lane's top surface on its 1 cm grid plus skirts; origin at the near-left corner (as the rough strip)."""
    dx, dy = LANE_LEN / (ncol - 1), LANE_W / (nrow - 1)
    verts, tris, uvs = [], [], []
    for r in range(nrow):
        for c in range(ncol):
            x, y = c * dx, r * dy
            verts.append(unreal.Vector(x, y, h[r * ncol + c]))
            uvs.append(unreal.Vector2D(x / UV_TILE_CM, y / UV_TILE_CM))
    for r in range(nrow - 1):
        for c in range(ncol - 1):
            a = r * ncol + c
            b, d, e = a + 1, a + ncol, a + ncol + 1
            tris += [unreal.IntVector(a, d, b), unreal.IntVector(b, d, e)]

    def skirt(idx):
        base = len(verts)
        for i in idx:
            p = verts[i]
            verts.append(unreal.Vector(p.x, p.y, -SKIRT))
            uvs.append(unreal.Vector2D(uvs[i].x, uvs[i].y))
        for k in range(len(idx) - 1):
            t0, t1, b0, b1 = idx[k], idx[k + 1], base + k, base + k + 1
            tris.extend([unreal.IntVector(t0, t1, b0), unreal.IntVector(t1, b1, b0)])

    skirt([c for c in range(ncol)])
    skirt([(nrow - 1) * ncol + c for c in reversed(range(ncol))])
    skirt([r * ncol + (ncol - 1) for r in range(nrow)])
    skirt([r * ncol for r in reversed(range(nrow))])

    buf = unreal.GeometryScriptSimpleMeshBuffers()
    buf.set_editor_property("vertices", verts)
    buf.set_editor_property("triangles", tris)
    buf.set_editor_property("uv0", uvs)
    dm = unreal.DynamicMesh()
    unreal.GeometryScript_MeshEdits.append_buffers_to_mesh(dm, buf, 0)
    unreal.GeometryScript_Normals.compute_split_normals(dm, unreal.GeometryScriptSplitNormalsOptions(),
                                                        unreal.GeometryScriptCalculateNormalsOptions())
    path = "%s/SM_Lane_%s" % (MESH_DIR, name)
    if EAL.does_asset_exist(path):
        EAL.delete_asset(path)
    opts = unreal.GeometryScriptCreateNewStaticMeshAssetOptions()
    opts.set_editor_property("enable_collision", True)
    opts.set_editor_property("collision_mode", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
    opts.set_editor_property("enable_recompute_tangents", True)
    sm, outcome = unreal.GeometryScript_NewAssetUtils.create_new_static_mesh_asset_from_mesh(dm, path, opts)
    if outcome != unreal.GeometryScriptOutcomePins.SUCCESS or not sm:
        raise RuntimeError("could not create %s" % path)
    sm.set_material(0, material)
    bs = sm.get_editor_property("body_setup")
    if bs:
        bs.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
    EAL.save_loaded_asset(sm, False)
    return sm, min(h), max(h)


def vec3d(v):
    out = unreal.Vector3d()
    for k, val in zip(("x", "y", "z"), v):
        out.set_editor_property(k, float(val))
    return out


def add_instance_component(actor, cls, name):
    hd = SDS.k2_gather_subobject_data_for_instance(actor)[0]
    new_h, fail = SDS.add_new_subobject(unreal.AddNewSubobjectParams(parent_handle=hd, new_class=cls))
    o = unreal.SubobjectDataBlueprintFunctionLibrary.get_object(unreal.SubobjectDataBlueprintFunctionLibrary.get_data(new_h))
    if not o:
        raise RuntimeError("could not add %s to %s: %s" % (name, actor.get_actor_label(), fail))
    SDS.rename_subobject(new_h, unreal.Text(name))
    return o


CUBE = EAL.load_asset("/Engine/BasicShapes/Cube")


def floor_box(label, center, size, material, friction):
    a = ell.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(*center))
    a.set_actor_label(label)
    smc = a.static_mesh_component
    smc.set_static_mesh(CUBE)
    smc.set_mobility(unreal.ComponentMobility.MOVABLE)
    smc.set_material(0, material)
    a.set_actor_scale3d(unreal.Vector(size[0] / 100.0, size[1] / 100.0, size[2] / 100.0))
    qc = add_instance_component(a, unreal.MjQuickConvertComponent, "MjQuickConvert")
    qc.set_editor_property("static", True)
    qc.set_editor_property("friction", vec3d(friction))
    return a


def build_map(env):
    name = env["name"]
    mat = EAL.load_asset(env["material"]) if EAL.does_asset_exist(env["material"]) else None
    if not mat:
        unreal.log_warning("[environments] %s: material %s not found, using the engine default" % (name, env["material"]))
        mat = EAL.load_asset("/Engine/BasicShapes/BasicShapeMaterial")
    nrow, ncol, h = read_heights(name)
    sm, hmin, hmax = build_lane_mesh(name, nrow, ncol, h, mat)

    path = "%s/Map_Env_%s" % (MAP_DIR, name)
    les.load_level(SRC_MAP)
    if not unreal.EditorLoadingAndSavingUtils.save_map(ues.get_editor_world(), path):
        raise RuntimeError("could not save %s" % path)
    les.load_level(path)
    world = ues.get_editor_world()
    actors = {a.get_actor_label(): a for a in ell.get_all_level_actors()}
    floor = actors.get("Floor")
    if not floor:
        raise RuntimeError("no Floor actor in %s" % SRC_MAP)
    ell.destroy_actor(floor)
    # The curb map's floor: centre (500, 0, -10), 4000 x 4000 x 20 cm. Four boxes around the lane replace it.
    fx0, fx1, fy0, fy1 = -1500.0, 2500.0, -2000.0, 2000.0
    hx0, hx1 = LANE_X0, LANE_X0 + LANE_LEN
    hy0, hy1 = LANE_Y - LANE_W / 2, LANE_Y + LANE_W / 2
    fr = env["friction"]
    for label, (x0, x1, y0, y1) in [("Floor_Back", (fx0, hx0, fy0, fy1)), ("Floor_Front", (hx1, fx1, fy0, fy1)),
                                    ("Floor_Left", (hx0, hx1, fy0, hy0)), ("Floor_Right", (hx0, hx1, hy1, fy1))]:
        floor_box(label, ((x0 + x1) / 2, (y0 + y1) / 2, -10.0), (x1 - x0, y1 - y0, 20.0), mat, fr)

    lane = ell.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(hx0, hy0, 0.0))
    lane.set_actor_label("Lane_" + name)
    smc = lane.static_mesh_component
    smc.set_static_mesh(sm)
    smc.set_mobility(unreal.ComponentMobility.STATIC)
    smc.set_collision_profile_name("BlockAll")

    hf = ell.spawn_actor_from_class(unreal.MjHeightfieldActor, unreal.Vector(hx0 + LANE_LEN / 2, LANE_Y, (hmin + hmax) / 2))
    hf.set_actor_label("MjHeightfield_" + name)
    hf.set_editor_property("resolution", HF_RES)
    hf.set_editor_property("h_field_name", "env_" + name.lower())
    hf.set_editor_property("trace_whitelist", [lane])
    hf.set_editor_property("force_recache", True)
    hf.bounds_box.set_box_extent(unreal.Vector(LANE_LEN / 2 - 0.5, LANE_W / 2 - 0.5, (hmax - hmin) / 2 + 5.0))

    start = actors.get("PlayerStart")
    if start:
        start.set_actor_location(unreal.Vector(-100.0, LANE_Y, 20.0), False, False)
        start.set_actor_rotation(unreal.Rotator(0, 0, 0), False)

    # A label above the lane's head, so a screenshot says which environment it is.
    txt = ell.spawn_actor_from_class(unreal.TextRenderActor, unreal.Vector(hx0, LANE_Y, 160.0), unreal.Rotator(0, 180, 0))
    txt.set_actor_label("EnvLabel")
    tc = txt.text_render
    tc.set_text(env.get("label", name))
    tc.set_editor_property("horizontal_alignment", unreal.HorizTextAligment.EHTA_CENTER)
    tc.set_editor_property("world_size", 18.0)

    if not unreal.EditorLoadingAndSavingUtils.save_map(world, path):
        raise RuntimeError("could not save %s" % path)
    log("saved %s: lane %.0f x %.0f cm, %+.1f..%+.1f cm, friction %s" % (path, LANE_LEN, LANE_W, hmin, hmax, fr))


ensure_imu()
built = 0
for env in CFG["environments"]:
    if ONLY and env["name"] != ONLY:
        continue
    build_map(env)
    built += 1
log("done: %d environment map(s) in %s" % (built, MAP_DIR))
