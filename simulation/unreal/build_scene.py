import os
import sys
import math
import random
import unreal

ROOT = "/Game/CollisionAvoidance"
MAT_DIR = ROOT + "/Materials2"
SCRIPT_DIR = os.path.dirname(os.path.abspath(globals().get("__file__", "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/build_scene.py")))
if not os.path.exists(os.path.join(SCRIPT_DIR, "gen_assets.py")):
    SCRIPT_DIR = "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal"
USE_GENERATED = True
TAG = "CA"

eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
mel = unreal.MaterialEditingLibrary
eal = unreal.EditorAssetLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()
SHAPES = {k: unreal.load_asset(f"/Engine/BasicShapes/{k}.{k}") for k in ("Cube", "Cylinder", "Sphere", "Cone")}

ASSETS = {
    "ego": "",
    "car": "",
    "bus": "",
    "truck": "",
    "angkot": "",
    "motorcycle": "",
    "bicycle": "",
    "person": "",
    "tree": "",
    "traffic_light": "",
    "street_lamp": "",
    "bus_stop": "",
    "motorcycle_parked": "",
    "cone": "",
    "barrier": "",
}

CS = "/Game/CitySampleVehicles"


def cs(folder, body, trans=None):
    b = f"{CS}/{folder}/Mesh/{body}.{body}"
    t = f"{CS}/{folder}/Mesh/{trans}.{trans}" if trans else None
    return (b, t)


CITY_SAMPLE = {
    "ego": [cs("vehicle05_Car", "SM_vehCar_vehicle05_LOD", "SM_All_Trans_vehCar_vehicle05")],
    "car": [
        cs("vehicle02_Car", "SM_vehCar_vehicle02_LOD", "SM_All_Trans_vehCar_vehicle02"),
        cs("vehicle03_Car", "SM_vehCar_vehicle03_LOD", "SM_All_Trans_vehCar_vehicle03"),
        cs("vehicle06_Car", "SM_vehCar_vehicle06_LOD", "SM_All_Trans_vehCar_vehicle06"),
        cs("vehicle12_Car", "SM_vehCar_vehicle12_LOD", "SM_All_Trans_vehCar_vehicle12"),
        cs("vehicle13_Car", "SM_vehCar_vehicle13_LOD", "SM_All_Trans_vehCar_vehicle13"),
    ],
    "angkot": [cs("vehicle01_Van", "SM_vehVan_vehicle01_LOD", "SM_All_Trans_vehVan_vehicle01")],
    "bus": [cs("vehicle10_Bus", "SM_vehBus_vehicle10_LOD", "SM_vehBus_vehicle10_Trans")],
    "truck": [cs("vehicle09_Van", "SM_vehVan_vehicle09_LOD", "SM_All_Trans_vehVan_vehicle09")],
    "heavy": [
        cs("vehicle11_Truck", "SM_vehTruck_vehicle11_LOD", "SM_All_Trans_vehTruck_vehicle11"),
        cs("vehicle04_Truck", "SM_vehTruck_vehicle04_LOD", "SM_All_Trans_vehTruck_vehicle04"),
        cs("vehicle08_Truck", "SM_vehTruck_vehicle08_LOD", "SM_All_Trans_vehTruck_vehicle08"),
    ],
}
USE_CITY_SAMPLE = True


def use_city_sample(kind, name, x, y, yaw, folder, tags):
    options = CITY_SAMPLE.get(kind) if USE_CITY_SAMPLE else None
    if not options:
        return None
    body_path, trans_path = options[sum(ord(ch) for ch in name) % len(options)]
    if not eal.does_asset_exist(body_path.rsplit(".", 1)[0]):
        return None
    body = unreal.load_asset(body_path)
    box = body.get_bounding_box()
    a = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100, y * 100, -box.min.z), unreal.Rotator(0, 0, yaw))
    a.static_mesh_component.set_static_mesh(body)
    a.set_actor_label(name)
    tag_actor(a, folder, tags)
    if trans_path and eal.does_asset_exist(trans_path.rsplit(".", 1)[0]):
        g = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100, y * 100, -box.min.z), unreal.Rotator(0, 0, yaw))
        g.static_mesh_component.set_static_mesh(unreal.load_asset(trans_path))
        g.set_actor_label(f"{name}_Glass")
        tag_actor(g, folder)
        g.attach_to_actor(a, "", unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, False)
    length = (box.max.x - box.min.x) / 100.0
    if kind == "ego":
        roof = (box.max.z - box.min.z)
        cx = (box.max.x + box.min.x) / 200.0 - 0.3
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        for pname, material, lx, lz, sx, sz, shape in (
            ("LidarBase", "Trim", cx, roof / 100 + 0.04, 0.45, 0.08, "Cylinder"),
            ("Lidar", "Trim", cx, roof / 100 + 0.17, 0.3, 0.18, "Cylinder"),
            ("LidarRing", "Cyan", cx, roof / 100 + 0.27, 0.31, 0.015, "Cylinder"),
        ):
            k = part(f"{name}_{pname}", material, x + lx * c, y + lx * s, lz, sx, sx, sz, shape, yaw=yaw, folder=folder, tags=tags)
            k.attach_to_actor(a, "", unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, False)
    if kind in HEADLIGHT_KINDS:
        add_headlights(a, name, x, y, yaw, length)
    return a


CROWD = "/Game/CitySampleCrowd"
USE_CROWD = True
CROWD_OUTFITS = {
    "m": {
        "top": ["buttonDown", "buttonDown_blazer", "buttonDown_tie", "buttonOpen", "buttonOpen_blazer", "crewneck", "crewneck_blazer", "turtleneck"],
        "bottom": ["jeans", "jeansLong", "jeans_belt", "slacks", "slacks_belt"],
        "shoes": ["loafers", "oxfords"],
        "hair": ["Hair_S_BuzzCut", "Hair_S_Messy", "Hair_S_CurlyFade", "Hair_M_SideSweptFringe", "Hair_S_PulledBack", "Hair_S_AfroFade"],
        "walk": "Anims/Loco/MTN_Set/MTN_N_Walk_F_VarB",
        "idle": ["Anims/Loco/MTN_Set/MTN_N_Idle", "Anims/Loco/MTN_Set/MTN_N_Idle_B", "Anims/Loco/MTN_Set/MTN_N_Idle_C"],
    },
    "f": {
        "top": ["buttonDown", "buttonOpen", "scoopneck", "scoopneck_croppedJacket", "turtleneck", "buttonOpen_blazer"],
        "bottom": ["jeans", "jeans_belt", "skirt", "slacks"],
        "shoes": ["dressFlats", "loafers", "oxfords"],
        "hair": ["Hair_S_LowPonytail", "Hair_M_BobCurly", "Hair_S_Updo", "Hair_S_Pixie", "Hair_S_Coil", "Hair_S_Messy"],
        "walk": "Anims/Loco/FTN_Set/FTN_N_Walk_F",
        "idle": ["Anims/Loco/FTN_Set/FTN_N_Idle_Base", "Anims/Loco/FTN_Set/FTN_N_Idle_VarA", "Anims/Loco/FTN_Set/FTN_N_Idle_VarB"],
    },
}
_groom_index = {}


def crowd_asset(rel):
    path = f"{CROWD}/{rel}"
    return unreal.load_asset(path) if eal.does_asset_exist(path) else None


def groom_index():
    if not _groom_index:
        for p in eal.list_assets(f"{CROWD}/Character", recursive=True, include_folder=False):
            base = p.rsplit(".", 1)[0]
            name = base.rsplit("/", 1)[-1]
            if "/Hair/Hair/" in base and "_" in name and not any(k in name for k in ("CardsMesh", "Follicle", "Helmet")):
                _groom_index.setdefault(name, base)
    return _groom_index


def ground_z(x, y):
    if abs(y + 300) < 20:
        return 0.0 if abs(y + 300) < 3.5 else 0.18
    if abs(x) < 80 and abs(y) < 80:
        on_road = (abs(y) < 7 and abs(x) < 77) or (abs(x) < 7 and abs(y) < 77)
        return 0.0 if on_road else 0.15
    return 0.0


def use_crowd(name, x, y, yaw, folder, tags, height=1.75):
    if not USE_CROWD or not eal.does_asset_exist(f"{CROWD}/Blueprints/BP_CrowdCharacter"):
        return None
    seed = sum(ord(ch) * (i + 1) for i, ch in enumerate(name))
    rng = random.Random(seed)
    g = "f" if (seed % 2 or height < 1.5) else "m"
    cfg = CROWD_OUTFITS[g]
    sex = "Female" if g == "f" else "Male"
    face_id = f"{g}_00{rng.randint(1, 6)}"
    mesh_dir = f"Character/{sex}/NormalWeight/Meshes/{g}_tal_nrw_"
    cls = eal.load_blueprint_class(f"{CROWD}/Blueprints/BP_CrowdCharacter")
    a = eas.spawn_actor_from_class(cls, unreal.Vector(x * 100, y * 100, ground_z(x, y) * 100), unreal.Rotator(0, 0, yaw - 90))
    a.set_actor_label(name)
    tag_actor(a, folder, tags)
    if height < 1.5:
        a.set_actor_scale3d(unreal.Vector(height / 1.7, height / 1.7, height / 1.7))
    parts = {c.get_name(): c for c in a.get_components_by_class(unreal.ActorComponent)}
    choice = {
        "SkeletalMeshComponent0": "base", "Body": "body",
        "Top": rng.choice(cfg["top"]), "Bottom": rng.choice(cfg["bottom"]), "Shoes": rng.choice(cfg["shoes"]),
    }
    for comp_name, piece in choice.items():
        mesh = crowd_asset(mesh_dir + piece)
        if comp_name in parts and mesh:
            parts[comp_name].set_skeletal_mesh_asset(mesh)
    face = crowd_asset(f"Character/{sex}/{face_id}/Face/{face_id}_nrw_FaceMesh")
    if "Face" in parts and face:
        parts["Face"].set_skeletal_mesh_asset(face)
    style = rng.choice(cfg["hair"])
    gi = groom_index()
    for comp_name in ("Hair", "Mustache", "Beard"):
        if comp_name not in parts:
            continue
        comp = parts[comp_name]
        if comp_name == "Hair" and style in gi:
            binding = f"{CROWD}/Character/{sex}/GroomBindings/GB_{face_id}_nrw_FaceMesh_{style}"
            comp.set_editor_property("groom_asset", unreal.load_asset(gi[style]))
            if eal.does_asset_exist(binding):
                comp.set_editor_property("binding_asset", unreal.load_asset(binding))
            comp.set_visibility(True)
        else:
            comp.set_visibility(False)
    walking = any(k in name for k in ("Crossing", "Occluded", "Child"))
    anim = crowd_asset(cfg["walk"] if walking else rng.choice(cfg["idle"]))
    root = parts.get("SkeletalMeshComponent0")
    if root and anim:
        try:
            root.set_editor_property("update_animation_in_editor", True)
        except Exception:
            pass
        root.set_animation_mode(unreal.AnimationMode.ANIMATION_SINGLE_NODE)
        root.override_animation_data(anim, True, True, rng.uniform(0, 1), 1.0)
    return a


TARGET_SIZE = {
    "ego": ("x", 4.4), "car": ("x", 4.5), "bus": ("x", 12.0), "truck": ("x", 7.0),
    "angkot": ("x", 4.3), "motorcycle": ("x", 2.0), "bicycle": ("x", 1.75),
    "person": ("z", 1.75), "tree": ("z", 6.0), "traffic_light": ("z", 5.0),
    "street_lamp": ("z", 8.0), "bus_stop": ("x", 4.0),
    "motorcycle_parked": ("x", 2.0), "cone": ("z", 0.75), "barrier": ("x", 2.0),
}

NOISE = {
    "Asphalt": ((0.05, 0.05, 0.055), (0.022, 0.022, 0.026), (0.7, 0.95), 0.004),
    "AsphaltWet": ((0.022, 0.022, 0.026), (0.012, 0.012, 0.015), (0.04, 0.3), 0.006),
    "Sidewalk": ((0.42, 0.41, 0.39), (0.3, 0.29, 0.28), (0.75, 0.9), 0.012),
    "Grass": ((0.05, 0.14, 0.03), (0.13, 0.2, 0.05), (0.8, 0.95), 0.003),
    "Concrete": ((0.48, 0.47, 0.45), (0.34, 0.33, 0.32), (0.8, 0.95), 0.008),
    "Building": ((0.66, 0.64, 0.6), (0.52, 0.5, 0.47), (0.85, 0.95), 0.0015),
    "Ruko": ((0.8, 0.66, 0.45), (0.55, 0.6, 0.58), (0.85, 0.95), 0.0012),
    "Leaf": ((0.04, 0.13, 0.025), (0.1, 0.2, 0.04), (0.75, 0.9), 0.02),
    "Leaf2": ((0.06, 0.16, 0.03), (0.14, 0.22, 0.05), (0.75, 0.9), 0.015),
    "Bark": ((0.1, 0.06, 0.035), (0.05, 0.035, 0.025), (0.85, 0.95), 0.05),
}
CLEARCOAT = ("CarWhite", "AngkotBlue", "PaintRed", "PaintBlue", "PaintBlack", "PaintSilver", "BusWhite")
PAINTS = ["PaintSilver", "PaintRed", "PaintBlue", "PaintBlack", "CarWhite", "PaintSilver"]

PALETTE = {
    "Asphalt": ((0.035, 0.035, 0.04), 0.85, 0.0, 0.0),
    "AsphaltWet": ((0.02, 0.02, 0.025), 0.08, 0.0, 0.0),
    "Sidewalk": ((0.35, 0.34, 0.32), 0.8, 0.0, 0.0),
    "Grass": ((0.06, 0.16, 0.04), 0.9, 0.0, 0.0),
    "PaintWhite": ((0.8, 0.8, 0.8), 0.6, 0.0, 0.0),
    "PaintYellow": ((0.75, 0.5, 0.05), 0.6, 0.0, 0.0),
    "CarWhite": ((0.85, 0.85, 0.86), 0.25, 0.3, 0.0),
    "Trim": ((0.03, 0.03, 0.035), 0.4, 0.2, 0.0),
    "Glass": ((0.04, 0.055, 0.07), 0.06, 1.0, 0.0),
    "Tire": ((0.015, 0.015, 0.015), 0.9, 0.0, 0.0),
    "Cyan": ((0.0, 0.8, 0.75), 0.3, 0.0, 6.0),
    "TailRed": ((0.8, 0.02, 0.02), 0.3, 0.0, 4.0),
    "Hazard": ((1.0, 0.45, 0.0), 0.3, 0.0, 8.0),
    "BusWhite": ((0.8, 0.8, 0.8), 0.35, 0.1, 0.0),
    "AngkotBlue": ((0.03, 0.18, 0.55), 0.35, 0.2, 0.0),
    "Metal": ((0.25, 0.26, 0.27), 0.45, 0.8, 0.0),
    "Concrete": ((0.42, 0.41, 0.39), 0.85, 0.0, 0.0),
    "Building": ((0.6, 0.58, 0.55), 0.9, 0.0, 0.0),
    "Ruko": ((0.72, 0.62, 0.48), 0.9, 0.0, 0.0),
    "Roof": ((0.25, 0.12, 0.08), 0.8, 0.0, 0.0),
    "Bark": ((0.12, 0.07, 0.04), 0.9, 0.0, 0.0),
    "Leaf": ((0.04, 0.14, 0.03), 0.85, 0.0, 0.0),
    "Cone": ((0.9, 0.2, 0.02), 0.5, 0.0, 0.0),
    "Cloth": ((0.12, 0.2, 0.3), 0.9, 0.0, 0.0),
    "Skin": ((0.45, 0.3, 0.2), 0.7, 0.0, 0.0),
    "Lamp": ((1.0, 0.85, 0.6), 0.3, 0.0, 10.0),
    "Leaf2": ((0.06, 0.16, 0.03), 0.85, 0.0, 0.0),
    "Pants": ((0.03, 0.04, 0.08), 0.85, 0.0, 0.0),
    "Hair": ((0.02, 0.015, 0.01), 0.6, 0.0, 0.0),
    "Amber": ((1.0, 0.5, 0.02), 0.3, 0.0, 0.3),
    "GreenLamp": ((0.05, 1.0, 0.3), 0.3, 0.0, 0.3),
    "Glass2": ((0.05, 0.07, 0.09), 0.08, 1.0, 0.0),
    "WindowLit": ((1.0, 0.78, 0.45), 0.3, 0.0, 3.0),
    "PaintRed": ((0.45, 0.02, 0.02), 0.25, 0.3, 0.0),
    "PaintBlue": ((0.02, 0.06, 0.25), 0.25, 0.3, 0.0),
    "PaintBlack": ((0.01, 0.01, 0.012), 0.25, 0.3, 0.0),
    "PaintSilver": ((0.45, 0.46, 0.48), 0.25, 0.8, 0.0),
}
_mats = {}
GEN = {}


def load_generator():
    global GEN
    if not USE_GENERATED or not hasattr(unreal, "GeometryScript_Primitives"):
        return
    g = {}
    with open(os.path.join(SCRIPT_DIR, "gen_assets.py"), encoding="utf-8") as fh:
        exec(compile(fh.read(), os.path.join(SCRIPT_DIR, "gen_assets.py"), "exec"), g)
    GEN = g


PH_DIR = ROOT + "/PolyHaven"
PH_MAP = {"Asphalt": "M_PH_Asphalt", "AsphaltWet": "M_PH_AsphaltWet", "Sidewalk": "M_PH_Sidewalk", "Grass": "M_PH_Grass", "Concrete": "M_PH_Concrete"}


def mat(name):
    if name in _mats:
        return _mats[name]
    if name in PH_MAP and eal.does_asset_exist(f"{PH_DIR}/{PH_MAP[name]}"):
        _mats[name] = unreal.load_asset(f"{PH_DIR}/{PH_MAP[name]}")
        return _mats[name]
    path = f"{MAT_DIR}/M_{name}"
    if eal.does_asset_exist(path):
        _mats[name] = unreal.load_asset(path)
        return _mats[name]
    rgb, rough, metal, emit = PALETTE[name]
    m = tools.create_asset(f"M_{name}", MAT_DIR, unreal.Material, unreal.MaterialFactoryNew())
    if name in NOISE:
        c1, c2, (r1, r2), scale = NOISE[name]
        noise = mel.create_material_expression(m, unreal.MaterialExpressionNoise, -900, 0)
        noise.set_editor_property("scale", scale)
        noise.set_editor_property("levels", 6)
        noise.set_editor_property("output_min", 0.0)
        noise.set_editor_property("output_max", 1.0)
        fine = mel.create_material_expression(m, unreal.MaterialExpressionNoise, -900, 300)
        fine.set_editor_property("scale", scale * 12)
        fine.set_editor_property("levels", 3)
        fine.set_editor_property("output_min", 0.0)
        fine.set_editor_property("output_max", 1.0)
        mix = mel.create_material_expression(m, unreal.MaterialExpressionLinearInterpolate, -650, 100)
        mel.connect_material_expressions(noise, "", mix, "A")
        mel.connect_material_expressions(fine, "", mix, "B")
        mix.set_editor_property("const_alpha", 0.3)
        a = mel.create_material_expression(m, unreal.MaterialExpressionConstant3Vector, -650, -200)
        a.set_editor_property("constant", unreal.LinearColor(c1[0], c1[1], c1[2], 1.0))
        b = mel.create_material_expression(m, unreal.MaterialExpressionConstant3Vector, -650, -100)
        b.set_editor_property("constant", unreal.LinearColor(c2[0], c2[1], c2[2], 1.0))
        col = mel.create_material_expression(m, unreal.MaterialExpressionLinearInterpolate, -400, -150)
        mel.connect_material_expressions(a, "", col, "A")
        mel.connect_material_expressions(b, "", col, "B")
        mel.connect_material_expressions(mix, "", col, "Alpha")
        mel.connect_material_property(col, "", unreal.MaterialProperty.MP_BASE_COLOR)
        ra = mel.create_material_expression(m, unreal.MaterialExpressionConstant, -650, 250)
        ra.set_editor_property("r", r1)
        rb = mel.create_material_expression(m, unreal.MaterialExpressionConstant, -650, 350)
        rb.set_editor_property("r", r2)
        rl = mel.create_material_expression(m, unreal.MaterialExpressionLinearInterpolate, -400, 250)
        mel.connect_material_expressions(ra, "", rl, "A")
        mel.connect_material_expressions(rb, "", rl, "B")
        mel.connect_material_expressions(noise, "", rl, "Alpha")
        mel.connect_material_property(rl, "", unreal.MaterialProperty.MP_ROUGHNESS)
    else:
        c = mel.create_material_expression(m, unreal.MaterialExpressionConstant3Vector, -400, 0)
        c.set_editor_property("constant", unreal.LinearColor(rgb[0], rgb[1], rgb[2], 1.0))
        mel.connect_material_property(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
        r = mel.create_material_expression(m, unreal.MaterialExpressionConstant, -400, 200)
        r.set_editor_property("r", rough)
        mel.connect_material_property(r, "", unreal.MaterialProperty.MP_ROUGHNESS)
    if name in CLEARCOAT:
        try:
            m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_CLEAR_COAT)
            names = [n for n in dir(unreal.MaterialProperty) if n.startswith("MP_")]
            cd0 = next((n for n in names if n.replace("_", "") in ("MPCUSTOMDATA0", "MPCLEARCOAT")), None)
            cd1 = next((n for n in names if n.replace("_", "") in ("MPCUSTOMDATA1", "MPCLEARCOATROUGHNESS")), None)
            if cd0 and cd1:
                cc = mel.create_material_expression(m, unreal.MaterialExpressionConstant, -400, 500)
                cc.set_editor_property("r", 1.0)
                mel.connect_material_property(cc, "", getattr(unreal.MaterialProperty, cd0))
                ccr = mel.create_material_expression(m, unreal.MaterialExpressionConstant, -400, 600)
                ccr.set_editor_property("r", 0.03)
                mel.connect_material_property(ccr, "", getattr(unreal.MaterialProperty, cd1))
        except Exception as e:
            unreal.log_warning(f"[CollisionAvoidance] clear coat skipped for {name}: {e}")
    if metal:
        mt = mel.create_material_expression(m, unreal.MaterialExpressionConstant, -400, 300)
        mt.set_editor_property("r", metal)
        mel.connect_material_property(mt, "", unreal.MaterialProperty.MP_METALLIC)
    if emit:
        e = mel.create_material_expression(m, unreal.MaterialExpressionConstant3Vector, -400, 400)
        e.set_editor_property("constant", unreal.LinearColor(rgb[0] * emit, rgb[1] * emit, rgb[2] * emit, 1.0))
        mel.connect_material_property(e, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    mel.recompile_material(m)
    eal.save_loaded_asset(m)
    _mats[name] = m
    return m


def tag_actor(a, folder, extra=()):
    a.set_folder_path(f"CollisionAvoidance/{folder}")
    a.set_editor_property("tags", [unreal.Name(TAG)] + [unreal.Name(t) for t in extra])


def part(label, material, x, y, z, sx, sy, sz, shape="Cube", roll=0.0, pitch=0.0, yaw=0.0, folder="Env", tags=()):
    a = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100, y * 100, z * 100), unreal.Rotator(roll, pitch, yaw))
    comp = a.static_mesh_component
    comp.set_static_mesh(SHAPES[shape])
    comp.set_material(0, mat(material))
    a.set_actor_scale3d(unreal.Vector(sx, sy, sz))
    a.set_actor_label(label)
    tag_actor(a, folder, tags)
    return a


def slab(label, material, x0, x1, y0, y1, top, thick=0.1, folder="Env", tags=()):
    return part(label, material, (x0 + x1) / 2, (y0 + y1) / 2, top - thick / 2, abs(x1 - x0), abs(y1 - y0), thick, folder=folder, tags=tags)


def use_asset(kind, name, x, y, yaw, folder, tags, size=None, paint=None):
    if kind == "person":
        try:
            human = use_crowd(name, x, y, yaw, folder, tags, size or 1.75)
            if human:
                return human
        except Exception as e:
            unreal.log_warning(f"[CollisionAvoidance] crowd fallback for {name}: {e}")
    real = use_city_sample(kind, name, x, y, yaw, folder, tags)
    if real:
        return real
    path = ASSETS.get(kind, "")
    if isinstance(path, (list, tuple)):
        path = path[sum(ord(ch) for ch in name) % len(path)] if path else ""
    if path and "." in path.split("/")[-1]:
        check = path.rsplit(".", 1)[0]
    else:
        check = path
    if not path or not eal.does_asset_exist(check):
        return None
    mesh = unreal.load_asset(path)
    if not isinstance(mesh, unreal.StaticMesh):
        unreal.log_warning(f"[CollisionAvoidance] {path} is not a StaticMesh, using blockout for {kind}")
        return None
    box = mesh.get_bounding_box()
    axis, target = TARGET_SIZE[kind]
    if size:
        target = size
    extent = {"x": box.max.x - box.min.x, "z": box.max.z - box.min.z}[axis]
    k = target * 100 / extent if extent > 0 else 1.0
    a = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100, y * 100, -box.min.z * k), unreal.Rotator(0, 0, yaw))
    a.static_mesh_component.set_static_mesh(mesh)
    if paint:
        a.static_mesh_component.set_material(0, mat(paint))
    a.set_actor_scale3d(unreal.Vector(k, k, k))
    a.set_actor_label(name)
    tag_actor(a, folder, tags)
    if kind in HEADLIGHT_KINDS:
        add_headlights(a, name, x, y, yaw, TARGET_SIZE[kind][1] if not size else size)
    return a


HEADLIGHT_KINDS = ("ego", "car", "bus", "truck", "angkot", "motorcycle")


def add_headlights(vehicle, name, x, y, yaw, length):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    offsets = (0.0,) if length < 2.5 else (0.65, -0.65)
    for i, off in enumerate(offsets):
        fx = x + (length / 2 + 0.1) * c - off * s
        fy = y + (length / 2 + 0.1) * s + off * c
        light = eas.spawn_actor_from_class(unreal.SpotLight, unreal.Vector(fx * 100, fy * 100, 75), unreal.Rotator(0, -6, yaw))
        lc = light.get_component_by_class(unreal.SpotLightComponent)
        lc.set_editor_property("intensity_units", unreal.LightUnits.CANDELAS)
        lc.set_editor_property("intensity", 0.0)
        lc.set_editor_property("outer_cone_angle", 32.0)
        lc.set_editor_property("inner_cone_angle", 12.0)
        lc.set_editor_property("attenuation_radius", 4000.0)
        lc.set_editor_property("light_color", unreal.Color(255, 244, 225, 255))
        light.set_actor_label(f"{name}_Headlight{i}")
        tag_actor(light, "Lights", ("headlight",))
        light.attach_to_actor(vehicle, "", unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, False)


def assemble(name, x, y, yaw, parts, folder, tags=(), kind=None, size=None, paint=None):
    if kind:
        custom = use_asset(kind, name, x, y, yaw, folder, tags, size, paint)
        if custom:
            return custom
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    root = None
    for p in parts:
        pname, material, lx, ly, lz, sx, sy, sz = p[:8]
        shape = p[8] if len(p) > 8 else "Cube"
        roll = p[9] if len(p) > 9 else 0.0
        a = part(f"{name}_{pname}", material, x + lx * c - ly * s, y + lx * s + ly * c, lz, sx, sy, sz, shape, roll, 0.0, yaw, folder, tags)
        if root is None:
            root = a
            root.set_actor_label(name)
        else:
            a.attach_to_actor(root, "", unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, False)
    return root


def wheels(px, py, d, w, mat_name="Tire"):
    return [(f"Wheel{i}", mat_name, sx * px, sy * py, d / 2, d, d, w, "Cylinder", 90.0) for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)))]


def ego(name, x, y, yaw, folder="Vehicles", tags=("ego",)):
    return assemble(name, x, y, yaw, [
        ("Body", "CarWhite", 0, 0, 0.72, 4.4, 1.85, 0.62),
        ("Trim", "Trim", 0, 0, 0.42, 4.42, 1.87, 0.2),
        ("Cabin", "Glass", -0.25, 0, 1.28, 2.6, 1.7, 0.52),
        ("Roof", "CarWhite", -0.3, 0, 1.56, 2.3, 1.62, 0.06),
        ("Lidar", "Trim", -0.15, 0, 1.68, 0.3, 0.3, 0.18, "Cylinder"),
        ("CamL", "Trim", 0.85, 1.0, 1.02, 0.18, 0.12, 0.12),
        ("CamR", "Trim", 0.85, -1.0, 1.02, 0.18, 0.12, 0.12),
        ("Radar", "Trim", 2.21, 0, 0.55, 0.02, 0.5, 0.12),
        ("CyanStrip", "Cyan", 2.21, 0, 0.88, 0.02, 1.5, 0.04),
        ("TailLight", "TailRed", -2.21, 0, 0.88, 0.02, 1.6, 0.06),
    ] + wheels(1.35, 0.82, 0.72, 0.26), folder, tags, "ego")


def car(name, x, y, yaw, color="PaintSilver", hazard=False, folder="Vehicles", tags=()):
    p = [
        ("Body", color, 0, 0, 0.7, 4.5, 1.8, 0.6),
        ("Cabin", "Glass", -0.3, 0, 1.25, 2.4, 1.65, 0.5),
    ] + wheels(1.4, 0.8, 0.66, 0.24)
    if hazard:
        p += [("HazL", "Hazard", -2.26, 0.7, 0.85, 0.02, 0.25, 0.08), ("HazR", "Hazard", -2.26, -0.7, 0.85, 0.02, 0.25, 0.08)]
    return assemble(name, x, y, yaw, p, folder, tags, "car", None, color if color.startswith("Paint") or color == "CarWhite" else None)


def bus(name, x, y, yaw, folder="Vehicles", tags=()):
    return assemble(name, x, y, yaw, [
        ("Body", "BusWhite", 0, 0, 1.75, 12.0, 2.55, 2.9),
        ("Windows", "Glass", 0, 0, 2.25, 12.02, 2.57, 0.95),
        ("Skirt", "Trim", 0, 0, 0.5, 12.02, 2.57, 0.4),
    ] + wheels(4.0, 1.1, 1.0, 0.32), folder, tags, "bus")


def truck(name, x, y, yaw, folder="Vehicles", tags=()):
    return assemble(name, x, y, yaw, [
        ("Cargo", "BusWhite", -0.9, 0, 1.95, 5.2, 2.3, 2.7),
        ("Cab", "BusWhite", 2.6, 0, 1.35, 1.8, 2.2, 2.0),
        ("Windshield", "Glass", 3.51, 0, 1.75, 0.02, 2.0, 0.8),
    ] + wheels(2.4, 1.0, 0.92, 0.3), folder, tags, "truck")


def angkot(name, x, y, yaw, folder="Vehicles", tags=()):
    return assemble(name, x, y, yaw, [
        ("Body", "AngkotBlue", 0, 0, 1.05, 4.3, 1.7, 1.5),
        ("Windows", "Glass", -0.2, 0, 1.45, 3.6, 1.72, 0.5),
    ] + wheels(1.4, 0.75, 0.6, 0.2), folder, tags, "angkot")


def motorcycle(name, x, y, yaw, rider=True, folder="Vehicles", tags=()):
    p = [
        ("Body", "Trim", 0, 0, 0.62, 1.6, 0.3, 0.4),
        ("FrontWheel", "Tire", 0.7, 0, 0.3, 0.6, 0.6, 0.12, "Cylinder", 90.0),
        ("RearWheel", "Tire", -0.7, 0, 0.3, 0.6, 0.6, 0.12, "Cylinder", 90.0),
    ]
    if rider:
        p += [("Torso", "Cloth", -0.15, 0, 1.15, 0.42, 0.42, 0.62, "Cylinder"), ("Helmet", "Trim", -0.05, 0, 1.62, 0.3, 0.3, 0.3, "Sphere")]
    return assemble(name, x, y, yaw, p, folder, tags, "motorcycle" if rider else "motorcycle_parked")


def bicycle(name, x, y, yaw, folder="Vehicles", tags=()):
    return assemble(name, x, y, yaw, [
        ("Frame", "Metal", 0, 0, 0.62, 1.1, 0.06, 0.06),
        ("FrontWheel", "Tire", 0.52, 0, 0.34, 0.68, 0.68, 0.05, "Cylinder", 90.0),
        ("RearWheel", "Tire", -0.52, 0, 0.34, 0.68, 0.68, 0.05, "Cylinder", 90.0),
        ("Torso", "Cloth", -0.1, 0, 1.2, 0.4, 0.4, 0.62, "Cylinder"),
        ("Head", "Skin", 0.0, 0, 1.7, 0.24, 0.24, 0.24, "Sphere"),
    ], folder, tags, "bicycle")


def person(name, x, y, yaw, height=1.75, folder="Actors", tags=()):
    k = height / 1.75
    return assemble(name, x, y, yaw, [
        ("Legs", "Trim", 0, 0, 0.45 * k, 0.32 * k, 0.32 * k, 0.9 * k, "Cylinder"),
        ("Torso", "Cloth", 0, 0, 1.2 * k, 0.44 * k, 0.44 * k, 0.6 * k, "Cylinder"),
        ("Head", "Skin", 0, 0, 1.62 * k, 0.24 * k, 0.24 * k, 0.24 * k, "Sphere"),
    ], folder, tags, "person", height)


def tree(name, x, y, h=6.0):
    assemble(name, x, y, 0, [
        ("Trunk", "Bark", 0, 0, h * 0.25, 0.3, 0.3, h * 0.5, "Cylinder"),
        ("Crown", "Leaf", 0, 0, h * 0.7, h * 0.55, h * 0.55, h * 0.5, "Sphere"),
    ], "Props", (), "tree", h)


def traffic_light(name, x, y, yaw):
    assemble(name, x, y, yaw, [
        ("Pole", "Metal", 0, 0, 2.5, 0.16, 0.16, 5.0, "Cylinder"),
        ("Head", "Trim", 0, 0, 4.4, 0.35, 0.35, 1.0),
        ("Red", "TailRed", 0.18, 0, 4.72, 0.02, 0.22, 0.22),
    ], "Props", ("traffic_light",), "traffic_light")


def street_lamp(name, x, y, yaw):
    assemble(name, x, y, yaw, [
        ("Pole", "Metal", 0, 0, 4.0, 0.16, 0.16, 8.0, "Cylinder"),
        ("Arm", "Metal", 0.9, 0, 7.9, 1.8, 0.1, 0.1),
        ("Head", "Lamp", 1.75, 0, 7.8, 0.6, 0.3, 0.12),
    ], "Props", (), "street_lamp")
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    light = eas.spawn_actor_from_class(unreal.SpotLight, unreal.Vector((x + 1.75 * c) * 100, (y + 1.75 * s) * 100, 760), unreal.Rotator(0, -90, 0))
    lc = light.get_component_by_class(unreal.SpotLightComponent)
    lc.set_editor_property("intensity_units", unreal.LightUnits.CANDELAS)
    lc.set_editor_property("intensity", 0.0)
    lc.set_editor_property("outer_cone_angle", 60.0)
    lc.set_editor_property("attenuation_radius", 2500.0)
    light.set_actor_label(f"{name}_Light")
    tag_actor(light, "Lights", ("lamp",))


def bus_stop(name, x, y, yaw):
    assemble(name, x, y, yaw, [
        ("Roof", "Metal", 0, 0, 2.6, 4.0, 1.6, 0.08),
        ("Back", "Glass", 0, -0.75, 1.3, 4.0, 0.05, 2.4),
        ("Bench", "Metal", 0, -0.4, 0.45, 3.0, 0.4, 0.06),
        ("PostL", "Metal", -1.95, 0.75, 1.3, 0.08, 0.08, 2.6),
        ("PostR", "Metal", 1.95, 0.75, 1.3, 0.08, 0.08, 2.6),
    ], "Props", (), "bus_stop")


def cone(name, x, y):
    assemble(name, x, y, 0, [("Body", "Cone", 0, 0, 0.38, 0.35, 0.35, 0.75, "Cone")], "Props", (), "cone")


def barrier(name, x, y, yaw):
    assemble(name, x, y, yaw, [("Body", "Concrete", 0, 0, 0.45, 2.0, 0.5, 0.9)], "Props", (), "barrier")


_bld_cache = {}


def building(name, x, y, sx, sy, h, material="Building"):
    style = "ruko" if material == "Ruko" else ("office" if material == "Building" else None)
    if USE_GENERATED and GEN and style:
        key = (style, sx, sy, h)
        try:
            if key not in _bld_cache:
                _bld_cache[key] = GEN["gen_building"](mat, sx, sy, h, style)
            mesh = unreal.load_asset(_bld_cache[key])
            a = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100, y * 100, 0), unreal.Rotator(0, 0, 0))
            a.static_mesh_component.set_static_mesh(mesh)
            a.set_actor_label(name)
            tag_actor(a, "Buildings", ("building",))
            return a
        except Exception as e:
            unreal.log_warning(f"[CollisionAvoidance] building {name} fallback: {e}")
    part(name, material, x, y, h / 2, sx, sy, h, folder="Buildings")


def dashes(prefix, axis, start, end, offset, length=3.0, gap=6.0, width=0.15, material="PaintWhite", x0=0.0, y0=0.0):
    i, p = 0, start
    while p + length <= end:
        c = p + length / 2
        if axis == "x":
            part(f"{prefix}{i}", material, x0 + c, y0 + offset, 0.005, length, width, 0.01, folder="Markings")
        else:
            part(f"{prefix}{i}", material, x0 + offset, y0 + c, 0.005, width, length, 0.01, folder="Markings")
        i, p = i + 1, p + length + gap


def zebra(prefix, axis, center, half_width, x0=0.0, y0=0.0, depth=4.0):
    n = int(half_width * 2 / 1.0)
    for i in range(n):
        o = -half_width + 0.5 + i * 1.0
        if axis == "x":
            part(f"{prefix}{i}", "PaintWhite", x0 + center, y0 + o, 0.005, depth, 0.5, 0.01, folder="Markings")
        else:
            part(f"{prefix}{i}", "PaintWhite", x0 + o, y0 + center, 0.005, 0.5, depth, 0.01, folder="Markings")


def build_intersection():
    L, W, SW = 77.0, 7.0, 3.0
    slab("Int_RoadX", "Asphalt", -L, L, -W, W, 0.0, folder="Intersection", tags=("road",))
    slab("Int_RoadY", "Asphalt", -W, W, -L, L, -0.001, folder="Intersection", tags=("road",))
    for sx in (1, -1):
        for sy in (1, -1):
            q = f"{'E' if sx > 0 else 'W'}{'N' if sy > 0 else 'S'}"
            slab(f"Int_SidewalkX_{q}", "Sidewalk", sx * W, sx * L, sy * W, sy * (W + SW), 0.15, 0.3, "Intersection")
            slab(f"Int_SidewalkY_{q}", "Sidewalk", sx * (W + SW), sx * W, sy * (W + SW), sy * L, 0.15, 0.3, "Intersection")
            slab(f"Int_Block_{q}", "Grass", sx * (W + SW), sx * L, sy * (W + SW), sy * L, 0.12, 0.25, "Intersection")
            traffic_light(f"TL_{q}", sx * (W + 1.0), sy * (W + 1.0), 0 if sx < 0 else 180)
            building(f"Bld_{q}_A", sx * 40, sy * 30, 18, 14, 14 + 6 * (sx > 0))
            building(f"Bld_{q}_B", sx * 30, sy * 55, 14, 16, 22 - 6 * (sy > 0))
            for k, d in enumerate((25, 50, 72)):
                tree(f"Tree_{q}_X{k}", sx * d, sy * (W + 2.2))
                tree(f"Tree_{q}_Y{k}", sx * (W + 2.2), sy * d)
    for side in (1, -1):
        tag = "E" if side > 0 else "W"
        part(f"Int_CenterX_{tag}", "PaintWhite", side * (W + L) / 2, 0, 0.005, L - W, 0.15, 0.01, folder="Markings")
        part(f"Int_CenterY_{tag}", "PaintWhite", 0, side * (W + L) / 2, 0.005, 0.15, L - W, 0.01, folder="Markings")
        for off in (3.5, -3.5):
            a, b = (W + 5.5, L) if side > 0 else (-L, -(W + 5.5))
            dashes(f"Int_DashX_{tag}{off}_", "x", a, b, off)
            dashes(f"Int_DashY_{tag}{off}_", "y", a, b, off)
        zebra(f"Int_ZebraX_{tag}_", "x", side * (W + 2.5), W)
        zebra(f"Int_ZebraY_{tag}_", "y", side * (W + 2.5), W)
    part("Int_Stop_W", "PaintWhite", -(W + 5.0), -W / 2, 0.005, 0.4, W, 0.01, folder="Markings")
    part("Int_Stop_E", "PaintWhite", W + 5.0, W / 2, 0.005, 0.4, W, 0.01, folder="Markings")
    part("Int_Stop_S", "PaintWhite", W / 2, -(W + 5.0), 0.005, W, 0.4, 0.01, folder="Markings")
    part("Int_Stop_N", "PaintWhite", -W / 2, W + 5.0, 0.005, W, 0.4, 0.01, folder="Markings")
    bus_stop("BusStop_W", -29, -(W + 1.9), 0)
    for k, d in enumerate((15, 40, 65)):
        for sy in (1, -1):
            street_lamp(f"Lamp_WX{k}_{sy}", -d, sy * (W + SW - 0.3), -90 * sy)
            street_lamp(f"Lamp_EX{k}_{sy}", d, sy * (W + SW - 0.3), -90 * sy)


def build_highway(oy=300.0):
    slab("Hwy_Road", "Asphalt", -160, 160, oy - 7.5, oy + 7.5, 0.0, folder="Highway", tags=("road",))
    slab("Hwy_Ramp", "Asphalt", -160, -40, oy - 12.0, oy - 7.5, 0.0, folder="Highway", tags=("road",))
    part("Hwy_EdgeL", "PaintWhite", 0, oy + 7.0, 0.005, 320, 0.2, 0.01, folder="Markings")
    part("Hwy_EdgeR", "PaintWhite", 0, oy - 7.0, 0.005, 320, 0.2, 0.01, folder="Markings")
    for off in (-2.3, 2.3):
        dashes(f"Hwy_Dash{off}_", "x", -160, 160, off, 6.0, 12.0, 0.2, y0=oy)
    part("Hwy_RailL", "Metal", 0, oy + 8.0, 0.55, 320, 0.15, 0.35, folder="Highway")
    part("Hwy_RailR", "Metal", 40, oy - 8.0, 0.55, 240, 0.15, 0.35, folder="Highway")
    part("Hwy_RailRamp", "Metal", -100, oy - 12.5, 0.55, 120, 0.15, 0.35, folder="Highway")
    for k in range(6):
        building(f"Hwy_Gantry{k}", -140 + k * 60, oy + 8.6, 0.4, 0.4, 7, "Metal")
    part("Tunnel_WallL", "Concrete", 135, oy + 8.5, 4.0, 50, 1.0, 8.0, folder="Highway")
    part("Tunnel_WallR", "Concrete", 135, oy - 8.5, 4.0, 50, 1.0, 8.0, folder="Highway")
    part("Tunnel_Roof", "Concrete", 135, oy, 8.5, 50, 18.0, 1.0, folder="Highway")
    car("Scn_C4_StalledCar", 40, oy, 0, "Building", True, tags=("scenario_c4",))
    for k, dy in enumerate((-1.5, -0.5, 0.5, 1.5)):
        cone(f"Scn_C4_Cone{k}", 28, oy + dy)
    truck("Scn_C5_CutInTruck", -60, oy + 2.0, -8, tags=("scenario_c5",))
    ego("Ego_Highway", -110, oy - 3.5, 0, tags=("ego", "scenario_c4", "scenario_c5"))


def build_indonesian_street(oy=-300.0):
    L = 120.0
    slab("Id_Road", "Asphalt", -L, L, oy - 3.5, oy + 3.5, 0.0, folder="IndonesianStreet", tags=("road",))
    dashes("Id_Center_", "x", -L, L, 0.0, 4.0, 4.0, 0.15, "PaintYellow", y0=oy)
    for sy in (1, -1):
        slab(f"Id_Sidewalk_{sy}", "Sidewalk", -L, L, oy + sy * 3.5, oy + sy * 6.0, 0.18, 0.3, "IndonesianStreet")
        for k in range(12):
            building(f"Id_Ruko_{sy}_{k}", -L + 10 + k * 20, oy + sy * 11, 18, 10, 7 + (k % 3) * 1.5, "Ruko")
            if not (USE_GENERATED and GEN):
                part(f"Id_RukoRoof_{sy}_{k}", "Roof", -L + 10 + k * 20, oy + sy * 11, 7.6 + (k % 3) * 1.5, 18.5, 10.5, 0.3, folder="Buildings")
        for k in range(10):
            motorcycle(f"Id_Parked_{sy}_{k}", -40 + k * 2.2 + (sy > 0) * 30, oy + sy * 3.0, 90, rider=False)
    assemble("Id_Warung", 20, oy - 5.0, 0, [
        ("Counter", "Ruko", 0, 0, 0.5, 3.0, 1.2, 1.0),
        ("Awning", "AngkotBlue", 0, 0.3, 2.4, 3.6, 2.0, 0.08),
    ], "IndonesianStreet")
    for sy in (1, -1):
        part(f"Id_JPOStair_{sy}", "Concrete", 60, oy + sy * 7.5, 2.9, 6.0, 2.0, 5.8, folder="IndonesianStreet")
    part("Id_JPODeck", "Concrete", 60, oy, 5.6, 2.5, 17.0, 0.4, folder="IndonesianStreet")
    part("Id_JPORailL", "Glass", 60, oy, 6.3, 0.05, 17.0, 1.0, folder="IndonesianStreet")
    angkot("Id_Angkot", 10, oy - 1.75, 0, tags=("scenario_c3",))
    for k, (dx, dy) in enumerate(((-25, -2.6), (-18, -0.9), (-12, -2.2), (-6, 0.6))):
        motorcycle(f"Scn_C3_Moto{k}", dx, oy + dy, 0, tags=("scenario_c3",))
    motorcycle("Scn_C3_CutIn", -36, oy - 1.0, -25, tags=("scenario_c3",))
    ego("Ego_Indonesia", -45, oy - 1.75, 0, tags=("ego", "scenario_c3"))


def build_scenarios():
    ego("Ego_Intersection", -70, -1.75, 0, tags=("ego", "scenario_c1", "scenario_c2"))
    bus("Scn_C2_Bus", -29, -5.25, 0, tags=("scenario_c2",))
    person("Scn_C2_PedOccluded", -22.3, -4.6, 90, tags=("scenario_c2",))
    person("Scn_C1_PedCrossing", -9.5, -8.0, 90, tags=("scenario_c1",))
    person("Scn_C1_Child", 9.5, 8.0, -90, 1.2, tags=("scenario_c1",))
    bicycle("Scn_Cyclist", 30, -5.25, 180, tags=("scenario_d3",))
    car("Traffic_Car1", 35, 1.75, 180, "PaintSilver")
    car("Traffic_Car2", -1.75, 40, -90, "PaintBlue")
    car("Traffic_Car3", 58, 5.25, 180, "PaintRed")
    car("Traffic_Car4", 5.25, -45, 90, "PaintBlack")
    car("Traffic_Car5", -5.25, 62, -90, "CarWhite")
    for k, (x, lane, kind) in enumerate(((-150, -4.6, "car"), (-80, 4.6, "car"), (-20, 0.0, "car"), (70, 4.6, "bus"), (95, -4.6, "car"), (150, 0.0, "truck"))):
        if kind == "car":
            car(f"Hwy_Traffic{k}", x, 300 + lane, 0, PAINTS[k % len(PAINTS)])
        elif kind == "bus":
            bus(f"Hwy_Traffic{k}", x, 300 + lane, 0)
        else:
            truck(f"Hwy_Traffic{k}", x, 300 + lane, 0)
    car("Id_Car1", 40, -298.25, 180, "PaintRed")
    car("Id_Car2", -80, -301.75, 0, "PaintSilver")
    angkot("Id_Angkot2", 75, -298.25, 180)
    for k in range(6):
        person(f"Id_Ped{k}", -60 + k * 23, -300 + (4.8 if k % 2 else -4.8), 90 if k % 2 else -90)


def build_city_traffic():
    queue = [
        ("N1", -5.25, 30, -90), ("N2", -5.25, 38.5, -90), ("N3", -1.75, 49, -90), ("N4", -5.25, 47, -90), ("N5", -1.75, 57.5, -90),
        ("S1", 1.75, -30, 90), ("S2", 1.75, -38.5, 90), ("S3", 5.25, -55, 90), ("S4", 1.75, -64, 90),
        ("E1", 45, 1.75, 180), ("E2", 70, 5.25, 180), ("E3", 54, 1.75, 180),
        ("W1", -55, -5.25, 0), ("W2", -45, -5.25, 0),
    ]
    for tag, x, y, yaw in queue:
        car(f"City_Car_{tag}", x, y, yaw)
    assemble("City_Heavy_N", -1.75, 68, -90, [("Body", "BusWhite", 0, 0, 1.6, 8.0, 2.5, 3.2)], "Vehicles", (), "heavy")
    assemble("City_Heavy_E", 66, 1.75, 180, [("Body", "BusWhite", 0, 0, 1.6, 8.0, 2.5, 3.2)], "Vehicles", (), "heavy")
    for k, (x, lane) in enumerate(((-130, 0.0), (-60, -4.6), (10, 4.6), (60, 0.0), (120, -4.6), (135, 4.6))):
        car(f"Hwy_City{k}", x, 300 + lane, 0)
    assemble("Hwy_Heavy0", -100, 304.6, 0, [("Body", "BusWhite", 0, 0, 1.6, 8.0, 2.5, 3.2)], "Vehicles", (), "heavy")
    assemble("Hwy_Heavy1", 100, 300.0, 0, [("Body", "BusWhite", 0, 0, 1.6, 8.0, 2.5, 3.2)], "Vehicles", (), "heavy")
    for k, x in enumerate((-100, -70, 60, 95)):
        car(f"Id_City{k}", x, -298.25 if k % 2 else -301.75, 180 if k % 2 else 0)


def build_world():
    part("Ground", "Grass", 0, 0, -0.4, 3000, 3000, 0.2, folder="Env", tags=("ground",))
    rng = random.Random(42)
    n = 0
    for i in range(3000):
        x, y = rng.uniform(-300, 300), rng.uniform(-420, 420)
        if abs(x) < 82 and abs(y) < 82:
            continue
        if 268 < y < 332 and -175 < x < 175:
            continue
        if -322 < y < -278 and -135 < x < 135:
            continue
        if abs(y) < 12 or abs(x) < 12:
            continue
        tree(f"Forest_{n}", x, y, rng.uniform(6.0, 12.0))
        n += 1
        if n >= 320:
            break


def build_environment():
    sun = eas.spawn_actor_from_class(unreal.DirectionalLight, unreal.Vector(0, 0, 3000), unreal.Rotator(0, -45, 30))
    sun.set_actor_label("Sun")
    tag_actor(sun, "Lighting", ("sun",))
    sc = sun.get_component_by_class(unreal.DirectionalLightComponent)
    sc.set_editor_property("atmosphere_sun_light", True)
    sc.set_editor_property("intensity", 10.0)
    for cls, label in ((unreal.SkyAtmosphere, "SkyAtmosphere"), (unreal.SkyLight, "SkyLight"), (unreal.ExponentialHeightFog, "HeightFog")):
        a = eas.spawn_actor_from_class(cls, unreal.Vector(0, 0, 0), unreal.Rotator(0, 0, 0))
        a.set_actor_label(label)
        tag_actor(a, "Lighting", (label.lower(),))
    if hasattr(unreal, "VolumetricCloud"):
        cloud = eas.spawn_actor_from_class(unreal.VolumetricCloud, unreal.Vector(0, 0, 0), unreal.Rotator(0, 0, 0))
        cloud.set_actor_label("VolumetricCloud")
        tag_actor(cloud, "Lighting", ("cloud",))
    sky = find("skylight")[0].get_component_by_class(unreal.SkyLightComponent)
    sky.set_editor_property("real_time_capture", True)
    ppv = eas.spawn_actor_from_class(unreal.PostProcessVolume, unreal.Vector(0, 0, 0), unreal.Rotator(0, 0, 0))
    ppv.set_editor_property("unbound", True)
    pps = ppv.get_editor_property("settings")
    for k, v in (("override_bloom_intensity", True), ("bloom_intensity", 0.9), ("override_vignette_intensity", True), ("vignette_intensity", 0.35),
                 ("override_auto_exposure_bias", True), ("auto_exposure_bias", 0.4), ("override_scene_fringe_intensity", True), ("scene_fringe_intensity", 0.4),
                 ("override_lens_flare_intensity", True), ("lens_flare_intensity", 0.6), ("override_white_temp", True), ("white_temp", 6200.0)):
        try:
            pps.set_editor_property(k, v)
        except Exception:
            pass
    ppv.set_editor_property("settings", pps)
    ppv.set_actor_label("PostProcess")
    tag_actor(ppv, "Lighting", ("ppv",))
    for label, loc, rot in (
        ("Cam_TopDown", (0, 0, 120), (0, -90, 0)),
        ("Cam_Chase_Intersection", (-80, -1.75, 3.5), (0, -8, 0)),
        ("Cam_Overview_Intersection", (-45, -45, 30), (0, -30, 45)),
        ("Cam_Chase_Highway", (-120, 296.5, 3.5), (0, -6, 0)),
        ("Cam_Chase_Indonesia", (-55, -301.75, 3.5), (0, -8, 0)),
    ):
        cam = eas.spawn_actor_from_class(unreal.CameraActor, unreal.Vector(loc[0] * 100, loc[1] * 100, loc[2] * 100), unreal.Rotator(*rot))
        cam.set_actor_label(label)
        tag_actor(cam, "Cameras")


def find(tag):
    return [a for a in eas.get_all_level_actors() if tag in [str(t) for t in a.get_editor_property("tags")]]


def clear():
    for a in find(TAG):
        eas.destroy_actor(a)


def weather(preset):
    sun = find("sun")[0]
    sc = sun.get_component_by_class(unreal.DirectionalLightComponent)
    fog = find("heightfog")[0].get_component_by_class(unreal.ExponentialHeightFogComponent)
    wet = preset in ("rain", "night_rain")
    night = preset in ("night", "night_rain")
    settings = {
        "clear": ((0, -40, 30), 10.0, 0.006, False),
        "night": ((0, -30, 200), 0.005, 0.003, False),
        "rain": ((0, -50, 30), 3.0, 0.03, True),
        "night_rain": ((0, -30, 200), 0.005, 0.012, True),
        "fog": ((0, -35, 30), 4.0, 0.3, True),
        "glare": ((0, -4, 180), 12.0, 0.004, False),
    }[preset]
    rot, intensity, density, volumetric = settings
    sun.set_actor_rotation(unreal.Rotator(*rot), False)
    sc.set_editor_property("intensity", intensity)
    fog.set_editor_property("fog_density", density)
    fog.set_editor_property("enable_volumetric_fog", volumetric)
    for a in find("lamp"):
        a.get_component_by_class(unreal.SpotLightComponent).set_editor_property("intensity", 3000.0 if night else 0.0)
    for a in find("road"):
        a.static_mesh_component.set_material(0, mat("AsphaltWet" if wet else "Asphalt"))
    dim = night or preset in ("rain", "fog")
    for a in find("headlight"):
        a.get_component_by_class(unreal.SpotLightComponent).set_editor_property("intensity", 12000.0 if dim else 0.0)
    for i, a in enumerate(find("building")):
        a.static_mesh_component.set_material(1, mat("WindowLit" if night and (i * 7) % 5 < 3 else "Glass"))
    try:
        ppv = find("ppv")[0]
        pps = ppv.get_editor_property("settings")
        pps.set_editor_property("override_auto_exposure_bias", True)
        pps.set_editor_property("auto_exposure_bias", -1.0 if night else (0.1 if preset in ("rain", "fog") else 0.4))
        ppv.set_editor_property("settings", pps)
    except Exception:
        pass
    try:
        cloud = find("cloud")
        sky = find("skylight")[0].get_component_by_class(unreal.SkyLightComponent)
        sky.set_editor_property("intensity", 0.08 if night else (0.7 if preset in ("rain", "fog") else 1.0))
    except Exception:
        pass
    unreal.log(f"[CollisionAvoidance] weather = {preset}")


def build():
    clear()
    load_generator()
    if GEN:
        generated = GEN["generate"](mat)
        for k, v in generated.items():
            if not ASSETS.get(k):
                ASSETS[k] = v
    with unreal.ScopedSlowTask(8, "Building Collision Avoidance scene") as task:
        task.make_dialog(True)
        for step in (build_environment, build_intersection, build_highway, build_indonesian_street, build_scenarios, build_city_traffic, build_world):
            task.enter_progress_frame(1, step.__name__)
            step()
        task.enter_progress_frame(1, "weather")
        weather("clear")
    unreal.log(f"[CollisionAvoidance] built {len(find(TAG))} actors")


args = sys.argv[1:]
if len(args) >= 2 and args[0] == "weather":
    weather(args[1])
elif args and args[0] == "clear":
    clear()
elif args and args[0] == "lib":
    pass
else:
    build()
