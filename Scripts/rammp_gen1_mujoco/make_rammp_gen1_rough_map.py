"""The curb level plus a rough-ground strip: Map_RammpGen1Rough_URL.

Step 2 of 2 (after make_rough_strip_heights.py). Copies Map_RammpGen1Curb_URL (left as it is) and adds a lane
1.5 m wide, 4 m to the left of the curbs (UE y = -400 cm):

  x 100..400 cm   cobblestones   /Game/Maps/RoughStrip/SM_RoughStrip_Cobble   (Megascans cobble material)
  x 400..700 cm   rough ground   /Game/Maps/RoughStrip/SM_RoughStrip_Rough

Each patch is a static mesh built from the heights, with complex collision (so Chaos and traces see the bumps),
and an AMjHeightfieldActor over it that samples that mesh into a MuJoCo heightfield at 512 x 512 (about 6 x 3 mm
cells), so the MuJoCo pawn drives on the same surface. The floor box is cut around the lane: a floor at z = 0 under
the strip would fill every joint and dip that sits below the floor. The PlayerStart moves to the head of the lane.

Run inside the editor, with PIE stopped:
    python Scripts/editor_remote_exec.py --file Scripts/rammp_gen1_mujoco/make_rammp_gen1_rough_map.py
"""

import os
import struct
import array

import unreal

SRC_MAP = "/Game/Maps/Map_RammpGen1Curb_URL"
MAP = "/Game/Maps/Map_RammpGen1Rough_URL"
MESH_DIR = "/Game/Maps/RoughStrip"
HERE = os.path.join(unreal.SystemLibrary.get_project_directory(), "Scripts", "rammp_gen1_mujoco")
LANE_Y = -400.0                       # cm, lane centre
LANE_X0, PATCH_LEN, PATCH_W = 100.0, 300.0, 150.0
PATCHES = [("Cobble", "cobble.bin", LANE_X0), ("Rough", "rough.bin", LANE_X0 + PATCH_LEN)]
COBBLE_MI = "/Game/Fab/Megascans/Surfaces/Cobblestone_tbjjai0s/Medium/tbjjai0s_tier_2/Materials/MI_CobbleStone"
ROUGH_MI, ROUGH_COLOR = "/Game/Maps/RoughStrip/MI_RoughStrip_Dirt", (0.22, 0.17, 0.12)
FRICTION = (1.0, 0.005, 0.0001)
SKIRT = 15.0                          # cm: side walls down into the floor's hole, so the edges do not look paper-thin
HF_RES = 512

EAL = unreal.EditorAssetLibrary
AT = unreal.AssetToolsHelpers.get_asset_tools()
ell = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
ues = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
SDS = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)

if ues.get_game_world() is not None:
    les.editor_request_end_play()
    raise RuntimeError("PIE was running -- stopped it; re-run this script")
if not EAL.does_asset_exist(SRC_MAP):
    raise RuntimeError("missing %s: run make_rammp_gen1_curb_map.py first" % SRC_MAP)


def read_heights(name):
    path = os.path.join(HERE, "rough_strip", name)
    if not os.path.exists(path):
        raise RuntimeError("missing %s: run make_rough_strip_heights.py first" % path)
    with open(path, "rb") as f:
        nrow, ncol = struct.unpack("<ii", f.read(8))
        h = array.array("f")
        h.frombytes(f.read())
    if len(h) != nrow * ncol:
        raise RuntimeError("%s: %d samples, expected %d" % (path, len(h), nrow * ncol))
    return nrow, ncol, h


def build_mesh(label, nrow, ncol, h, material):
    """Top surface on a 1 cm grid (x along the strip, y across), plus skirts down to -SKIRT; origin at the near-left corner."""
    dx = PATCH_LEN / (ncol - 1)
    dy = PATCH_W / (nrow - 1)
    verts, tris, uvs = [], [], []
    for r in range(nrow):
        for c in range(ncol):
            x, y = c * dx, r * dy
            verts.append(unreal.Vector(x, y, h[r * ncol + c]))
            uvs.append(unreal.Vector2D(x / 200.0, y / 200.0))
    for r in range(nrow - 1):
        for c in range(ncol - 1):
            a = r * ncol + c
            b, d, e = a + 1, a + ncol, a + ncol + 1
            # UE is left-handed: this winding faces up (+Z).
            tris += [unreal.IntVector(a, d, b), unreal.IntVector(b, d, e)]

    def skirt(idx):
        """A wall from the surface edge vertices idx (in order) down to -SKIRT."""
        base = len(verts)
        for i in idx:
            p = verts[i]
            verts.append(unreal.Vector(p.x, p.y, -SKIRT))
            uvs.append(unreal.Vector2D(uvs[i].x, uvs[i].y))
        for k in range(len(idx) - 1):
            t0, t1, b0, b1 = idx[k], idx[k + 1], base + k, base + k + 1
            tris.extend([unreal.IntVector(t0, t1, b0), unreal.IntVector(t1, b1, b0)])

    # Edges walked so each wall faces outward.
    skirt([c for c in range(ncol)])                                    # y = 0 side
    skirt([(nrow - 1) * ncol + c for c in reversed(range(ncol))])      # y = W side
    skirt([r * ncol + (ncol - 1) for r in range(nrow)])                # x = L end
    skirt([r * ncol for r in reversed(range(nrow))])                   # x = 0 end

    buf = unreal.GeometryScriptSimpleMeshBuffers()
    buf.set_editor_property("vertices", verts)
    buf.set_editor_property("triangles", tris)
    buf.set_editor_property("uv0", uvs)
    dm = unreal.DynamicMesh()
    unreal.GeometryScript_MeshEdits.append_buffers_to_mesh(dm, buf, 0)
    unreal.GeometryScript_Normals.compute_split_normals(dm, unreal.GeometryScriptSplitNormalsOptions(),
                                                        unreal.GeometryScriptCalculateNormalsOptions())
    path = "%s/SM_RoughStrip_%s" % (MESH_DIR, label)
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
    return sm


def vec3d(v):
    out = unreal.Vector3d()
    for k, val in zip(("x", "y", "z"), v):
        out.set_editor_property(k, float(val))
    return out


def add_component(actor, cls, name):
    hd = SDS.k2_gather_subobject_data_for_instance(actor)[0]
    new_h, fail = SDS.add_new_subobject(unreal.AddNewSubobjectParams(parent_handle=hd, new_class=cls))
    o = unreal.SubobjectDataBlueprintFunctionLibrary.get_object(unreal.SubobjectDataBlueprintFunctionLibrary.get_data(new_h))
    if not o:
        raise RuntimeError("could not add %s to %s: %s" % (name, actor.get_actor_label(), fail))
    SDS.rename_subobject(new_h, unreal.Text(name))
    return o


CUBE = EAL.load_asset("/Engine/BasicShapes/Cube")


def box(label, center, size):
    """As make_rammp_gen1_curb_map.py: a static, quick-converted box, the engine cube scaled to size cm."""
    a = ell.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(*center))
    a.set_actor_label(label)
    a.static_mesh_component.set_static_mesh(CUBE)
    a.static_mesh_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    a.set_actor_scale3d(unreal.Vector(size[0] / 100.0, size[1] / 100.0, size[2] / 100.0))
    qc = add_component(a, unreal.MjQuickConvertComponent, "MjQuickConvert")
    qc.set_editor_property("static", True)
    qc.set_editor_property("friction", vec3d(FRICTION))
    return a


# --- materials and meshes ------------------------------------------------------------------------
cobble_mi = EAL.load_asset(COBBLE_MI) if EAL.does_asset_exist(COBBLE_MI) else None
rough_mi = EAL.load_asset(ROUGH_MI) if EAL.does_asset_exist(ROUGH_MI) else None
if not rough_mi:
    rough_mi = AT.create_asset(ROUGH_MI.rsplit("/", 1)[1], MESH_DIR, unreal.MaterialInstanceConstant,
                               unreal.MaterialInstanceConstantFactoryNew())
rough_mi.set_editor_property("parent", EAL.load_asset("/Engine/BasicShapes/BasicShapeMaterial"))
unreal.MaterialEditingLibrary.set_material_instance_vector_parameter_value(rough_mi, "Color", unreal.LinearColor(*ROUGH_COLOR, 1.0))
EAL.save_loaded_asset(rough_mi, False)
if not cobble_mi:
    unreal.log_warning("[rammp_gen1_rough] %s not found: the cobbles get the dirt material" % COBBLE_MI)
    cobble_mi = rough_mi

meshes = {}
for label, fname, _ in PATCHES:
    nrow, ncol, h = read_heights(fname)
    meshes[label] = (build_mesh(label, nrow, ncol, h, cobble_mi if label == "Cobble" else rough_mi), min(h), max(h))
    print("[rammp_gen1_rough] SM_RoughStrip_%s: %dx%d, %.1f to %+.1f cm" % (label, ncol, nrow, min(h), max(h)))

# --- the level: a copy of the curb map ----------------------------------------------------------
les.load_level(SRC_MAP)   # nothing dirty to prompt about: checked by the caller, and this script saves all it touches
if EAL.does_asset_exist(MAP):
    unreal.SystemLibrary.collect_garbage()
    if not unreal.EditorLoadingAndSavingUtils.save_map(ues.get_editor_world(), MAP):
        raise RuntimeError("could not overwrite %s" % MAP)
elif not unreal.EditorLoadingAndSavingUtils.save_map(ues.get_editor_world(), MAP):
    raise RuntimeError("could not save %s" % MAP)
les.load_level(MAP)
world = ues.get_editor_world()
if not world.get_path_name().startswith(MAP + "."):
    raise RuntimeError("expected %s open, got %s" % (MAP, world.get_path_name()))

actors = {a.get_actor_label(): a for a in ell.get_all_level_actors()}
floor = actors.get("Floor")
if not floor:
    raise RuntimeError("no Floor actor in %s" % MAP)
# The curb map's floor: centre (500, 0, -10), 4000 x 4000 x 20 cm. Replace it with four boxes around the lane.
fx0, fx1, fy0, fy1 = 500.0 - 2000.0, 500.0 + 2000.0, -2000.0, 2000.0
hx0, hx1 = LANE_X0, LANE_X0 + PATCH_LEN * len(PATCHES)
hy0, hy1 = LANE_Y - PATCH_W / 2, LANE_Y + PATCH_W / 2
ell.destroy_actor(floor)
for label, (x0, x1, y0, y1) in [("Floor_Back", (fx0, hx0, fy0, fy1)), ("Floor_Front", (hx1, fx1, fy0, fy1)),
                                ("Floor_Left", (hx0, hx1, fy0, hy0)), ("Floor_Right", (hx0, hx1, hy1, fy1))]:
    box(label, ((x0 + x1) / 2, (y0 + y1) / 2, -10.0), (x1 - x0, y1 - y0, 20.0))

for label, _, x0 in PATCHES:
    sm, hmin, hmax = meshes[label]
    a = ell.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x0, hy0, 0.0))
    a.set_actor_label("RoughStrip_" + label)
    smc = a.static_mesh_component
    smc.set_static_mesh(sm)
    smc.set_mobility(unreal.ComponentMobility.STATIC)
    smc.set_collision_profile_name("BlockAll")

    # Sample a hair inside the mesh's footprint so no ray falls off its edge.
    hf = ell.spawn_actor_from_class(unreal.MjHeightfieldActor,
                                    unreal.Vector(x0 + PATCH_LEN / 2, LANE_Y, (hmin + hmax) / 2))
    hf.set_actor_label("MjHeightfield_" + label)
    hf.set_editor_property("resolution", HF_RES)
    hf.set_editor_property("h_field_name", "rough_strip_" + label.lower())
    hf.set_editor_property("trace_whitelist", [a])
    hf.set_editor_property("force_recache", True)
    hf.bounds_box.set_box_extent(unreal.Vector(PATCH_LEN / 2 - 0.5, PATCH_W / 2 - 0.5, (hmax - hmin) / 2 + 5.0))

start = actors.get("PlayerStart")
if start:
    start.set_actor_location(unreal.Vector(-100.0, LANE_Y, 20.0), False, False)
    start.set_actor_rotation(unreal.Rotator(0, 0, 0), False)

if not unreal.EditorLoadingAndSavingUtils.save_map(world, MAP):
    raise RuntimeError("could not save %s" % MAP)
print("[rammp_gen1_rough] saved %s: cobbles x %.0f..%.0f, rough x %.0f..%.0f, lane y %.0f, %d cm wide; PlayerStart at its head"
      % (MAP, LANE_X0, LANE_X0 + PATCH_LEN, LANE_X0 + PATCH_LEN, LANE_X0 + 2 * PATCH_LEN, LANE_Y, PATCH_W))
