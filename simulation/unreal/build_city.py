import os
import sys
import math
import random
import unreal

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/build_city.py")))
if not os.path.exists(os.path.join(HERE, "build_scene.py")):
    HERE = "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal"

LEVEL = "/Game/Maps/CityCompact"
G = {"__file__": os.path.join(HERE, "build_scene.py")}
_argv = sys.argv
sys.argv = ["build_scene.py", "lib"]
with open(os.path.join(HERE, "build_scene.py"), encoding="utf-8") as fh:
    exec(compile(fh.read(), G["__file__"], "exec"), G)
sys.argv = _argv

eas = G["eas"]
eal = G["eal"]
part, slab, mat, find = G["part"], G["slab"], G["mat"], G["find"]
car, bus, truck, angkot, motorcycle = G["car"], G["bus"], G["truck"], G["angkot"], G["motorcycle"]
person, ego, dashes, zebra, tag_actor = G["person"], G["ego"], G["dashes"], G["zebra"], G["tag_actor"]

ROADS = (-180.0, -90.0, 0.0, 90.0, 180.0)
HW = 7.0
SW = 4.0
EDGE = ROADS[-1] + HW + SW
INNER = (-90.0, 0.0, 90.0)
MESH_DIR = "/Game/CollisionAvoidance/Meshes"

# ---------------------------------------------------------------------------
# Curated AAA CitySample asset definitions (verified in UE 5.8 probe)
# ---------------------------------------------------------------------------
# (blueprint_path, w_m, d_m, h_m, ox_m, oy_m, min_z_m)
CS_BUILDINGS = {
    "chb": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_CHB_Ref_A1_N1", 16.22, 21.14, 66.75, 8.11, 0.08, 0.0),
    "chd": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_CHD_Ref_A1_N1", 85.00, 110.00, 60.54, 0.14, 0.58, 0.0),
    "che": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_CHE_Ref_A1_N1", 55.25, 42.11, 138.20, -0.25, -0.25, 0.0),
    "chf": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_CHF_Ref_A1_N1", 26.29, 27.70, 164.70, -0.04, -2.16, 0.0),
    "nyaa": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_NYAA_Ref_N1", 30.12, 6.75, 19.33, 0.01, 0.07, 0.0),
    "nyac": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_NYAC_Ref_N1", 30.12, 7.70, 20.14, 0.00, -0.05, 0.0),
    "sfb": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_SFB_Ref_N1", 65.93, 112.57, 26.74, 0.08, 0.06, 0.0),
    "sfj": ("/Game/CitySampleBuildings/Building/Library/Kit_Ref_Bldg/LevelInstance/BPP_SFJ_Ref_N1", 44.00, 59.00, 71.87, -0.12, -0.02, 0.0),
}

DOWNTOWN_BLDS = ("chb",)
OUTER_ROW_BLDS = ("nyaa", "nyac")
SKYLINE_BLDS = ()

# Verified Prop StaticMeshes (0 missing materials)
PROP_PATHS = {
    "bus_stop": "/Game/Prop/CITY/Kit_BusStop/Mesh/SM_CTY_BusStop_A01_N1",
    "billboards": [
        "/Game/Prop/CITY/Kit_Billboard/Mesh/SM_Billboard_A01_N1",
        "/Game/Prop/CITY/Kit_Billboard/Mesh/SM_Billboard_B01_N1",
        "/Game/Prop/CITY/Kit_Billboard/Mesh/SM_Billboard_C01_N1",
    ],
    "traffic_pole": "/Game/Prop/Kit_StreetLamp_A/Mesh/SM_StreetLamp_A_Pole_Large",
    "traffic_head": "/Game/Prop/Kit_StreetLamp_A/Mesh/SM_StreetLamp_A_TrafficLight",
    "walk_signal": "/Game/Prop/Kit_StreetLamp_A/Mesh/SM_StreetLamp_A_WalkSignal_01",
    "one_way": "/Game/Prop/Kit_StreetLamp_A/Mesh/SM_StreetLamp_A_OneWaySign",
    "street_lamps": [
        "/Game/Prop/Kit_StreetLamp_B/Mesh/SM_StreetLamp_B",
        "/Game/Prop/Kit_StreetLamp_C/Mesh/streetLampC",
    ],
    "park_lamp": "/Game/Prop/Kit_StreetLamp_E/Mesh/streetLamp_E",
    "trees": [
        "/Game/Prop/Kit_Tree_Alder/Mesh/Tree_Alder_A",
        "/Game/Prop/Kit_Tree_Birch/Mesh/SM_Tree_Birch_a",
        "/Game/Prop/Kit_Tree_Birch/Mesh/SM_Tree_Birch_b",
        "/Game/Prop/Kit_Tree_Birch/Mesh/SM_Tree_Birch_c",
        "/Game/Prop/Kit_Tree_Maple_Red/Mesh/Tree_Maple_Red_A",
        "/Game/Prop/Kit_Tree_Maple_Sugar/Mesh/Tree_Maple_A",
        "/Game/Prop/Kit_Tree_Maple_Sugar/Mesh/Tree_Maple_B",
    ],
    "park_trees": [
        "/Game/Prop/Kit_Tree_Alder/Mesh/Tree_Alder_A",
        "/Game/Prop/Kit_Tree_Alder/Mesh/Tree_Alder_B",
        "/Game/Prop/Kit_Tree_Birch/Mesh/SM_Tree_Birch_a",
        "/Game/Prop/Kit_Tree_Birch/Mesh/SM_Tree_Birch_b",
        "/Game/Prop/Kit_Tree_Maple_Red/Mesh/Tree_Maple_Red_A",
        "/Game/Prop/Kit_Tree_Maple_Sugar/Mesh/Tree_Maple_B",
    ],
    "tree_grate": "/Game/Prop/Kit_TreeBase_A/Mesh/SM_TreeBase_CircleGrill_A",
    "bicycle": "/Game/Prop/Kit_Bicycle_A/Mesh/SM_Bicycle_A_01",
    "cone": "/Game/Prop/Kit_Cone_C_A/Mesh/SM_Cone_C_A",
    "barricade": "/Game/Prop/Kit_Barricade_A/Mesh/SM_Barricade_A",
    "trashcan": "/Game/Prop/Kit_Trashcan_A/Mesh/SM_Trashcan_A_01",
    "bench_park": "/Game/Prop/Kit_bench_RR/mesh/SM_park_bench_N01",
    "bench_garden": "/Game/Prop/Kit_bench_RR/mesh/SM_garden_bench",
    "stop_sign": "/Game/Prop/Kit_StopSign_A/Mesh/SM_StopSign_A",
    "manhole": "/Game/Prop/Kit_ManholeCover_A/Mesh/SM_Kit_ManholeCover_A_01",
    "light_signs": [
        "/Game/Prop/BLDG/Kit_LightSign/Mesh/SM_BLDG_Prop_LightSign_SignShort_A01_N1",
        "/Game/Prop/BLDG/Kit_LightSign/Mesh/SM_BLDG_Prop_LightSign_SignTall_A01_N1",
        "/Game/Prop/BLDG/Kit_LightSign/Mesh/SM_BLDG_Prop_LightSign_SignFlush_A01_N1",
    ],
    "bg_city": [
        "/Game/Environment/Background_City/Mesh/SM_bgcitya",
        "/Game/Environment/Background_City/Mesh/SM_bgcityb",
    ],
}

_bp_cache = {}
_sm_cache = {}

G["PALETTE"].update({
    "Curb": ((0.28, 0.27, 0.26), 0.88, 0.0, 0.0),
    "BldCream": ((0.72, 0.66, 0.55), 0.9, 0.0, 0.0),
    "BldGrey": ((0.36, 0.37, 0.38), 0.85, 0.0, 0.0),
    "BldBrick": ((0.38, 0.17, 0.11), 0.9, 0.0, 0.0),
    "BldBlue": ((0.22, 0.3, 0.38), 0.5, 0.3, 0.0),
    "BldDark": ((0.12, 0.12, 0.13), 0.6, 0.2, 0.0),
    "LampWarm": ((1.0, 0.82, 0.58), 0.3, 0.0, 14.0),
})
G["NOISE"].update({
    "BldCream": ((0.74, 0.68, 0.57), (0.6, 0.55, 0.46), (0.85, 0.95), 0.0015),
    "BldGrey": ((0.4, 0.41, 0.42), (0.3, 0.3, 0.31), (0.8, 0.92), 0.0015),
    "BldBrick": ((0.42, 0.19, 0.12), (0.3, 0.13, 0.09), (0.85, 0.95), 0.004),
})


def load_sm(path):
    if path in _sm_cache:
        return _sm_cache[path]
    if not eal.does_asset_exist(path):
        _sm_cache[path] = None
        return None
    asset = unreal.load_asset(path)
    _sm_cache[path] = asset if isinstance(asset, unreal.StaticMesh) else None
    return _sm_cache[path]


def load_bp_class(path):
    if path in _bp_cache:
        return _bp_cache[path]
    if not eal.does_asset_exist(path):
        _bp_cache[path] = None
        return None
    cls = eal.load_blueprint_class(path)
    _bp_cache[path] = cls
    return cls


def on_road(x, y):
    if abs(x) > EDGE or abs(y) > EDGE:
        return False
    return any(abs(y - r) < HW for r in ROADS) or any(abs(x - r) < HW for r in ROADS)


def city_ground_z(x, y):
    return 0.0 if on_road(x, y) else 0.15


G["ground_z"] = city_ground_z


def spawn_prop(name, path, x, y, yaw=0.0, scale=1.0, z_override=None, folder="Props", tags=(), target_h=None, sink=0.0):
    sm = load_sm(path)
    if sm is None:
        return None
    box = sm.get_bounding_box()
    if target_h is not None and (box.max.z - box.min.z) > 1.0:
        scale = (target_h * 100.0) / (box.max.z - box.min.z)
    gz = city_ground_z(x, y) if z_override is None else z_override
    z_cm = gz * 100.0 - box.min.z * scale - sink * 100.0
    a = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100.0, y * 100.0, z_cm), unreal.Rotator(0, 0, yaw))
    a.static_mesh_component.set_static_mesh(sm)
    a.set_actor_scale3d(unreal.Vector(scale, scale, scale))
    a.set_actor_label(name)
    tag_actor(a, folder, tags)
    return a


def mesh_assets():
    names = {
        "ego": "Ego", "car": "Sedan", "angkot": "Angkot", "bus": "Bus", "truck": "Truck", "person": "Person",
        "motorcycle": "Motorcycle", "motorcycle_parked": "MotorcycleParked", "bicycle": "Bicycle",
        "street_lamp": "StreetLamp", "traffic_light": "TrafficLight", "bus_stop": "BusStop", "cone": "Cone", "barrier": "Barrier",
    }
    for kind, n in names.items():
        path = f"{MESH_DIR}/SM_{n}"
        if eal.does_asset_exist(path):
            G["ASSETS"][kind] = f"{path}.SM_{n}"
    trees = [f"{MESH_DIR}/SM_Tree{v}.SM_Tree{v}" for v in range(4) if eal.does_asset_exist(f"{MESH_DIR}/SM_Tree{v}")]
    G["ASSETS"]["tree"] = trees


# ---------------------------------------------------------------------------
# Upgraded CitySample building spawner
# ---------------------------------------------------------------------------
def spawn_cs_building(name, key, x, y, yaw=0.0, target_w=None, target_d=None, scale_xy=1.0, scale_z=None, folder="Buildings", ground_z=0.15):
    spec = CS_BUILDINGS.get(key)
    if not spec:
        return None
    path, bw, bd, bh, ox, oy, min_z = spec
    cls = load_bp_class(path)
    if cls is None:
        return None
    if target_w is not None and target_d is not None:
        # Preserve aspect or fit snugly inside the parcel footprint
        sx = target_w / bw
        sy = target_d / bd
        s = min(sx, sy)
        s_x, s_y = s, s
    else:
        s_x, s_y = scale_xy, scale_xy
    s_z = s_x if scale_z is None else scale_z
    # Rotate local center offset (ox, oy) by yaw so building center sits accurately at (x, y)
    rad = math.radians(yaw)
    c, s_ang = math.cos(rad), math.sin(rad)
    dx = (ox * s_x) * c - (oy * s_y) * s_ang
    dy = (ox * s_x) * s_ang + (oy * s_y) * c
    loc = unreal.Vector((x - dx) * 100.0, (y - dy) * 100.0, (ground_z - min_z * s_z) * 100.0)
    a = eas.spawn_actor_from_class(cls, loc, unreal.Rotator(0, 0, yaw))
    if not a:
        return None
    a.set_actor_scale3d(unreal.Vector(s_x, s_y, s_z))
    a.set_actor_label(name)
    tag_actor(a, folder, ("cs_building",))
    return a


def city_tree(name, x, y, h=9.0, park=False, add_grate=False):
    pool = PROP_PATHS["park_trees"] if park else PROP_PATHS["trees"]
    seed = sum(ord(ch) * (i + 1) for i, ch in enumerate(name))
    path = pool[seed % len(pool)]
    yaw = (seed * 53) % 360
    # Slight sink for Alder_B whose min_z=-1.96 is roots/base
    sink = 0.25 if "Tree_Alder_B" in path else 0.08
    t = spawn_prop(name, path, x, y, yaw=yaw, target_h=h, folder="Foliage", tags=("tree",), sink=sink)
    if t and add_grate and not park:
        spawn_prop(f"{name}_Grate", PROP_PATHS["tree_grate"], x, y, yaw=0.0, scale=1.0, z_override=0.155, folder="Props")
    if t is None:
        G["tree"](name, x, y, h)
    return t


def city_street_lamp(name, x, y, yaw, park=False):
    if park:
        path = PROP_PATHS["park_lamp"]
    else:
        pool = PROP_PATHS["street_lamps"]
        path = pool[sum(ord(ch) for ch in name) % len(pool)]
    lamp = spawn_prop(name, path, x, y, yaw=yaw + 90.0, scale=1.0, folder="Props", tags=("street_lamp",))
    if lamp is None:
        G["street_lamp"](name, x, y, yaw)
        return
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    light = eas.spawn_actor_from_class(unreal.SpotLight, unreal.Vector((x + 1.45 * c) * 100, (y + 1.45 * s) * 100, 740), unreal.Rotator(0, -82, yaw))
    lc = light.get_component_by_class(unreal.SpotLightComponent)
    lc.set_editor_property("intensity_units", unreal.LightUnits.CANDELAS)
    lc.set_editor_property("intensity", 0.0)
    lc.set_editor_property("outer_cone_angle", 65.0)
    lc.set_editor_property("inner_cone_angle", 32.0)
    lc.set_editor_property("attenuation_radius", 2800.0)
    lc.set_editor_property("light_color", unreal.Color(255, 224, 178, 255))
    light.set_actor_label(f"{name}_Light")
    tag_actor(light, "Lights", ("lamp",))


def city_traffic_light(name, x, y, yaw):
    pole = spawn_prop(f"{name}_Pole", PROP_PATHS["traffic_pole"], x, y, yaw=yaw + 90.0, scale=1.0, folder="Props", tags=("traffic_light",))
    if pole is None:
        G["traffic_light"](name, x, y, yaw)
        return
    rad = math.radians(yaw)
    c, s = math.cos(rad), math.sin(rad)
    # Attach real traffic light head and pedestrian walk signal on the mast
    spawn_prop(f"{name}_Head", PROP_PATHS["traffic_head"], x + c * 1.15, y + s * 1.15, yaw=yaw, scale=1.0, z_override=4.85, folder="Props", tags=("traffic_light",))
    spawn_prop(f"{name}_Walk", PROP_PATHS["walk_signal"], x + c * 0.25, y + s * 0.25, yaw=yaw + 90.0, scale=1.0, z_override=2.85, folder="Props")


def city_bus_stop(name, x, y, yaw):
    bs = spawn_prop(name, PROP_PATHS["bus_stop"], x, y, yaw=yaw + 90.0, scale=1.0, folder="Props", tags=("bus_stop",))
    if bs is None:
        G["bus_stop"](name, x, y, yaw)


def city_cone(name, x, y):
    c = spawn_prop(name, PROP_PATHS["cone"], x, y, yaw=0.0, scale=0.85, folder="Props", tags=("cone",))
    if c is None:
        G["cone"](name, x, y)


def city_bicycle(name, x, y, yaw, tags=()):
    b = spawn_prop(name, PROP_PATHS["bicycle"], x, y, yaw=yaw + 90.0, scale=1.0, folder="Vehicles", tags=tags)
    if b is None:
        G["bicycle"](name, x, y, yaw, tags=tags)


# ---------------------------------------------------------------------------
# Environment, ground, markings, curbs, blocks, skyline
# ---------------------------------------------------------------------------
def build_city_environment():
    G["build_environment"]()
    sun_list = find("sun")
    if sun_list:
        sun = sun_list[0]
        sc = sun.get_component_by_class(unreal.DirectionalLightComponent)
        sc.set_editor_property("light_color", unreal.Color(255, 246, 232, 255))
        sc.set_editor_property("cast_shadows", True)
        try:
            sc.set_editor_property("dynamic_shadow_distance_movablelight", 25000.0)
        except Exception:
            pass
    sky_list = find("skylight")
    if sky_list:
        sky = sky_list[0].get_component_by_class(unreal.SkyLightComponent)
        sky.set_editor_property("real_time_capture", True)
        sky.set_editor_property("intensity", 1.15)
    ppv_list = find("ppv")
    if ppv_list:
        pps = ppv_list[0].get_editor_property("settings")
        for k, v in (
            ("override_bloom_intensity", True), ("bloom_intensity", 0.65),
            ("override_vignette_intensity", True), ("vignette_intensity", 0.28),
            ("override_auto_exposure_bias", True), ("auto_exposure_bias", 0.25),
            ("override_white_temp", True), ("white_temp", 6300.0),
            ("override_color_saturation", True), ("color_saturation", unreal.Vector4(1.06, 1.06, 1.06, 1.0)),
            ("override_color_contrast", True), ("color_contrast", unreal.Vector4(1.05, 1.05, 1.05, 1.0)),
            ("override_film_slope", True), ("film_slope", 0.88),
            ("override_film_toe", True), ("film_toe", 0.55),
        ):
            try:
                pps.set_editor_property(k, v)
            except Exception:
                pass
        ppv_list[0].set_editor_property("settings", pps)


def build_ground():
    # Keep Ground 30 cm below road surface so Grass can NEVER z-fight/bleed through Asphalt!
    part("Ground", "Grass", 0, 0, -0.40, 2000, 2000, 0.20, folder="Env", tags=("ground",))
    for i, r in enumerate(ROADS):
        slab(f"Road_X{i}", "Asphalt", -EDGE, EDGE, r - HW, r + HW, 0.0, thick=0.20, folder="Roads", tags=("road",))
        slab(f"Road_Y{i}", "Asphalt", r - HW, r + HW, -EDGE, EDGE, -0.003, thick=0.20, folder="Roads", tags=("road",))
    for s, tag in ((1, "N"), (-1, "S")):
        slab(f"Edge_Sidewalk_{tag}", "Sidewalk", -EDGE, EDGE, s * (EDGE - SW), s * EDGE, 0.15, 0.30, "Roads")
        slab(f"Edge_Sidewalk_{'E' if s > 0 else 'W'}", "Sidewalk", s * (EDGE - SW), s * EDGE, -EDGE, EDGE, 0.15, 0.30, "Roads")


def build_markings():
    for r in ROADS:
        for a, b in zip(ROADS[:-1], ROADS[1:]):
            lo, hi = a + HW + 5.5, b - HW - 5.5
            mid, ln = (lo + hi) / 2, hi - lo
            # Double yellow center line for crisp arterial visibility
            for dy in (-0.14, 0.14):
                part(f"Center_X{r}_{a}_{dy}", "PaintYellow", mid, r + dy, 0.006, ln, 0.11, 0.01, folder="Markings")
                part(f"Center_Y{r}_{a}_{dy}", "PaintYellow", r + dy, mid, 0.006, 0.11, ln, 0.01, folder="Markings")
            for off in (3.5, -3.5):
                dashes(f"Dash_X{r}_{a}_{off}_", "x", lo, hi, r + off)
                dashes(f"Dash_Y{r}_{a}_{off}_", "y", lo, hi, r + off)
    for cx in INNER:
        for cy in INNER:
            for side in (1, -1):
                zebra(f"Zebra_{cx}_{cy}_X{side}_", "x", cx + side * (HW + 2.5), HW, y0=cy)
                zebra(f"Zebra_{cx}_{cy}_Y{side}_", "y", cy + side * (HW + 2.5), HW, x0=cx)
                part(f"Stop_X_{cx}_{cy}_{side}", "PaintWhite", cx + side * (HW + 5.1), cy + side * (HW / 2), 0.006, 0.42, HW - 0.4, 0.01, folder="Markings")
                part(f"Stop_Y_{cx}_{cy}_{side}", "PaintWhite", cx - side * (HW / 2), cy + side * (HW + 5.1), 0.006, HW - 0.4, 0.42, 0.01, folder="Markings")


def build_street_furniture():
    # Lightweight: traffic lights only at the main (0,0) intersection; stop signs at key inner corners
    for cx in INNER:
        for cy in INNER:
            for sx in (1, -1):
                for sy in (1, -1):
                    if cx == 0.0 and cy == 0.0:
                        city_traffic_light(f"TL_{cx}_{cy}_{sx}{sy}", cx + sx * (HW + 1.0), cy + sy * (HW + 1.0), 0 if sx < 0 else 180)
                    elif (sx > 0) == (sy > 0):
                        spawn_prop(f"Stop_{cx}_{cy}_{sx}{sy}", PROP_PATHS["stop_sign"], cx + sx * (HW + 1.1), cy + sy * (HW + 1.1), yaw=0 if sx < 0 else 180, scale=1.0, folder="Props")
    k = 0
    for r in INNER:
        for a, b in zip(ROADS[:-1], ROADS[1:]):
            mid = (a + b) / 2
            for s in (1, -1):
                # Street lamps along the inner arterial roads only
                city_street_lamp(f"Lamp_X{k}_{s}", mid, r + s * (HW + SW - 0.6), -90 * s)
                city_street_lamp(f"Lamp_Y{k}_{s}", r + s * (HW + SW - 0.6), mid, 180 if s > 0 else 0)
            k += 1
    # Sparse framing trees with real iron tree grates + benches/trashcans near main (0,0) intersection
    for sx in (1, -1):
        for sy in (1, -1):
            city_tree(f"MainTree_{sx}_{sy}_0", sx * 24.0, sy * (HW + 2.4), 8.5, add_grate=True)
            city_tree(f"MainTree_{sx}_{sy}_1", sx * (HW + 2.4), sy * 24.0, 8.0, add_grate=True)
            spawn_prop(f"MainTrash_{sx}_{sy}", PROP_PATHS["trashcan"], sx * (HW + 2.8), sy * 14.5, yaw=0.0, scale=1.0, folder="Props")
            spawn_prop(f"MainBench_{sx}_{sy}", PROP_PATHS["bench_park"], sx * 19.0, sy * (HW + 3.0), yaw=0.0 if sy < 0 else 180.0, scale=1.0, folder="Props")
    # Manhole covers along the main intersection corridor for realistic asphalt texture breakup
    for mx in (-95.0, -68.0, -40.0, 18.0, 48.0, 76.0):
        spawn_prop(f"MH_Main_{mx}", PROP_PATHS["manhole"], mx, -3.5, yaw=0.0, scale=1.0, z_override=0.006, folder="Markings")


def block_centers():
    return [((a + b) / 2, (c + d) / 2) for a, b in zip(ROADS[:-1], ROADS[1:]) for c, d in zip(ROADS[:-1], ROADS[1:])]


PARKS = {(135.0, -45.0), (-135.0, 135.0)}


def add_block_curb(bi, bx, by, half):
    t = 0.28
    h = 0.17
    for s, tag in ((1, "N"), (-1, "S")):
        part(f"Curb_{bi}_{tag}", "Curb", bx, by + s * (half - t / 2), h / 2, half * 2, t, h, folder="Blocks")
    for s, tag in ((1, "E"), (-1, "W")):
        part(f"Curb_{bi}_{tag}", "Curb", bx + s * (half - t / 2), by, h / 2, t, half * 2, h, folder="Blocks")


# Lightweight single-mesh houses/ruko/low offices (already built in /Game/CollisionAvoidance/Meshes)
HOUSE_MESHES = [
    f"{MESH_DIR}/SM_Bld_ruko_18x10x70",
    f"{MESH_DIR}/SM_Bld_ruko_18x10x85",
    f"{MESH_DIR}/SM_Bld_ruko_18x10x100",
    f"{MESH_DIR}/SM_Bld_ruko_18x18x80",
    f"{MESH_DIR}/SM_Bld_ruko_18x18x120",
]
LOW_OFFICE_MESHES = [
    f"{MESH_DIR}/SM_Bld_office_18x14x140",
    f"{MESH_DIR}/SM_Bld_office_18x18x120",
    f"{MESH_DIR}/SM_Bld_office_18x18x160",
]
HOUSE_SKINS = ("Ruko", "BldCream", "BldBrick", "BldGrey", "Building")


def spawn_house(name, path, x, y, yaw=0.0, skin="Ruko", folder="Buildings"):
    sm = load_sm(path)
    if sm is None:
        return None
    box = sm.get_bounding_box()
    # Seat firmly at z=0.10 (5 cm below sidewalk top 0.15 m) so ZERO floating gap ever appears
    z_cm = 10.0 - box.min.z
    a = eas.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(x * 100.0, y * 100.0, z_cm), unreal.Rotator(0, 0, yaw))
    a.static_mesh_component.set_static_mesh(sm)
    a.static_mesh_component.set_material(0, mat(skin))
    a.set_actor_label(name)
    tag_actor(a, folder, ("house",))
    return a


def build_blocks(rng):
    """Balanced lightweight layout for MATLAB/Simulink:
    - 8 real CitySample BPP_NYAA/NYAC buildings (uniform scale 1.0, sunk cleanly at z=0.05)
    - Lightweight single-mesh houses/ruko lining roads so blocks feel alive, NOT empty
    - Open grass lawns/parks with trees & curbs and zero heavy skyline bloat
    """
    half = 45.0 - HW        # 38.0 m -> 76x76 m block incl. sidewalk
    inner = 45.0 - HW - SW  # 34.0 m -> 68x68 m lot

    CURATED_BLDS = {
        (-45.0, -45.0): ("nyaa", 0.0, 24.0, 180.0, 1.0, 1.0),   # SW corner of main intersection
        (45.0, -45.0):  ("nyac", 0.0, 24.0, 180.0, 1.0, 1.0),   # SE corner of main intersection
        (-45.0, 45.0):  ("nyac", 0.0, -24.0, 0.0, 1.0, 1.0),    # NW corner of main intersection
        (45.0, 45.0):   ("nyaa", 0.0, -24.0, 0.0, 1.0, 1.0),    # NE corner of main intersection
        (45.0, -135.0): ("nyaa", 0.0, 24.0, 180.0, 1.0, 1.0),   # Along C3 corridor
        (135.0, 45.0):  ("nyac", -24.0, 0.0, 90.0, 1.0, 1.0),   # Along C4 corridor
        (-45.0, 135.0): ("nyaa", 0.0, -24.0, 0.0, 1.0, 1.0),    # Along C5 corridor
        (135.0, -135.0): ("nyac", -24.0, 0.0, 90.0, 1.0, 1.0),  # Outer accent building
    }

    for bi, (bx, by) in enumerate(block_centers()):
        slab(f"Block_{bi}_Sidewalk", "Sidewalk", bx - half, bx + half, by - half, by + half, 0.15, 0.3, "Blocks")
        add_block_curb(bi, bx, by, half)

        if (bx, by) in PARKS:
            slab(f"Block_{bi}_Lawn", "Grass", bx - inner, bx + inner, by - inner, by + inner, 0.16, 0.04, "Blocks")
            slab(f"Block_{bi}_PathA", "Sidewalk", bx - inner, bx + inner, by - 1.5, by + 1.5, 0.18, 0.04, "Blocks")
            slab(f"Block_{bi}_PathB", "Sidewalk", bx - 1.5, bx + 1.5, by - inner, by + inner, 0.18, 0.04, "Blocks")
            spawn_prop(f"ParkBench_{bi}", PROP_PATHS["bench_garden"], bx + 5.0, by + 5.0, yaw=-135.0, scale=0.85, z_override=0.19, folder="Props")
            for t in range(6):
                x, y = rng.uniform(-inner + 6.0, inner - 6.0), rng.uniform(-inner + 6.0, inner - 6.0)
                if abs(x) < 6.0 or abs(y) < 6.0:
                    continue
                city_tree(f"Park_{bi}_{t}", bx + x, by + y, rng.uniform(7.5, 11.5), park=True)
            continue

        if (bx, by) in CURATED_BLDS:
            key, ox, oy, yaw, sxy, sz = CURATED_BLDS[(bx, by)]
            slab(f"Block_{bi}_Plaza", "Concrete", bx - inner, bx + inner, by - inner, by + inner, 0.16, 0.04, "Blocks")
            spawn_cs_building(f"HeroBld_{bi}", key, bx + ox, by + oy, yaw=yaw, scale_xy=sxy, scale_z=sz, ground_z=0.05)
            # Subtle light sign on building corner for extra urban character
            spawn_prop(f"LSign_{bi}", PROP_PATHS["light_signs"][bi % len(PROP_PATHS["light_signs"])],
                       bx + ox + 13.0, by + oy + (3.6 if oy < 0 else -3.6), yaw=90.0 if oy < 0 else -90.0, scale=1.0, z_override=4.2, folder="Props")
            # Pair with 2 lightweight ruko/houses on the opposite side of the block so it looks lively
            sy = -1.0 if oy > 0 else 1.0
            for k, dx in enumerate((-14.0, 14.0)):
                hpath = HOUSE_MESHES[(bi + k) % len(HOUSE_MESHES)]
                spawn_house(f"House_{bi}_{k}", hpath, bx + dx, by + sy * 18.0, yaw=0.0 if sy > 0 else 180.0, skin=HOUSE_SKINS[(bi + k) % len(HOUSE_SKINS)])
            city_tree(f"BldTree_{bi}_0", bx - inner + 6.0, by - inner + 6.0, 8.2, park=True)
            city_tree(f"BldTree_{bi}_1", bx + inner - 6.0, by + inner - 6.0, 8.8, park=True)
            city_tree(f"BldTree_{bi}_2", bx + inner - 6.0, by - inner + 6.0, 7.6, park=True)
            city_tree(f"BldTree_{bi}_3", bx - inner + 6.0, by + inner - 6.0, 8.0, park=True)
            continue

        # Neighborhood blocks: grass lot + 3 neat street-facing houses/ruko + trees + occasional billboard
        slab(f"Block_{bi}_Lawn", "Grass", bx - inner, bx + inner, by - inner, by + inner, 0.16, 0.04, "Blocks")
        facing_y = 1.0 if by < 0 else -1.0
        for k, dx in enumerate((-16.0, 16.0)):
            hpath = (LOW_OFFICE_MESHES if (bi + k) % 4 == 0 else HOUSE_MESHES)[(bi + k) % (len(LOW_OFFICE_MESHES) if (bi + k) % 4 == 0 else len(HOUSE_MESHES))]
            spawn_house(f"NbrHouse_{bi}_{k}", hpath, bx + dx, by + facing_y * 18.0, yaw=0.0 if facing_y < 0 else 180.0, skin=HOUSE_SKINS[(bi + k) % len(HOUSE_SKINS)])
        # Small courtyard house on the opposite edge for a cozy residential feel
        spawn_house(f"NbrHouse_{bi}_2", HOUSE_MESHES[bi % 3], bx, by - facing_y * 18.0, yaw=0.0 if facing_y > 0 else 180.0, skin=HOUSE_SKINS[(bi + 2) % len(HOUSE_SKINS)])
        if bi % 4 == 1:
            spawn_prop(f"Billboard_{bi}", PROP_PATHS["billboards"][bi % len(PROP_PATHS["billboards"])],
                       bx + (-24.0 if bx < 0 else 24.0), by - facing_y * 26.0, yaw=0.0 if by > 0 else 180.0, scale=0.8, folder="Props")
        for ti, (tx, ty) in enumerate(((-20.0, -10.0), (20.0, -10.0), (-20.0, 10.0), (20.0, 10.0))):
            city_tree(f"LawnTree_{bi}_{ti}", bx + tx, by + ty, rng.uniform(7.5, 11.0), park=True)


def build_skyline(rng):
    # Intentionally omitted for lightweight MATLAB/Simulink performance
    return


SCENARIO_SEGMENTS = {("x", 0.0, -90.0), ("x", 0.0, 0.0), ("y", 0.0, -90.0), ("y", 0.0, 0.0), ("x", -90.0, 0.0), ("y", 90.0, 0.0), ("x", 90.0, -90.0)}


def lanes(axis, r):
    if axis == "x":
        return [(r - 1.75, 0), (r - 5.25, 0), (r + 1.75, 180), (r + 5.25, 180)]
    return [(r + 1.75, 90), (r + 5.25, 90), (r - 1.75, -90), (r - 5.25, -90)]


def build_traffic(rng):
    """Exactly 8 real CitySampleVehicles (plus 1 Hero Ego = 9 total vehicles).
    Every single vehicle moves along a mathematically non-overlapping lane/segment:
    ZERO static cars, ZERO motorcycles, ZERO collisions at every frame t in [0, 12]s.
    """
    global MOVING_TRAFFIC
    MOVING_TRAFFIC = []
    # (label, kind, x0, y0, x1, y1, yaw, paint)
    specs = [
        # Main road (y = 0) eastbound outer lane (y = -5.25), kept well ahead of Ego's overtake zone
        ("Traffic_X_East_1", "car",    -10.0, -5.25,  70.0, -5.25,   0.0, "PaintSilver"),
        ("Traffic_X_East_2", "bus",     85.0, -5.25, 160.0, -5.25,   0.0, None),
        # Main road (y = 0) westbound lanes (completely separate from eastbound)
        ("Traffic_X_West_1", "car",    120.0,  1.75,  30.0,  1.75, 180.0, "PaintRed"),
        ("Traffic_X_West_2", "car",    -25.0,  5.25,-115.0,  5.25, 180.0, "PaintBlue"),
        # Dedicated North-South roads (x = +90 and x = -90)
        ("Traffic_Y_North_1","truck",   91.75,-70.0,  91.75, 20.0,  90.0, None),
        ("Traffic_Y_South_1","car",    -91.75, 80.0, -91.75, 16.0, -90.0, "CarWhite"),
        # Dedicated South (y = -90) and North (y = +90) corridors
        ("Traffic_S_Angkot", "angkot", -60.0,-91.75,  30.0,-91.75,   0.0, None),
        ("Traffic_N_Car",    "car",   -110.0, 91.75, -25.0, 91.75,   0.0, "PaintBlack"),
    ]
    for label, kind, x0, y0, x1, y1, yaw, paint in specs:
        if kind == "car":
            v = car(label, x0, y0, yaw, paint or "PaintSilver")
        elif kind == "bus":
            v = bus(label, x0, y0, yaw)
        elif kind == "truck":
            v = truck(label, x0, y0, yaw)
        elif kind == "angkot":
            v = angkot(label, x0, y0, yaw)
        else:
            v = None
        if v is not None:
            MOVING_TRAFFIC.append((v, x0, y0, x1, y1, yaw))


def upgrade_hero_ego_sensors(ego_actor, x, y, yaw):
    """Add an unmistakable autonomous vehicle sensor suite to our primary test car."""
    if ego_actor is None:
        return
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    def attach_part(label, mat_name, lx, ly, lz, sx, sy, sz, shape="Cube"):
        wx = x + lx * c - ly * s
        wy = y + lx * s + ly * c
        a = part(label, mat_name, wx, wy, lz, sx, sy, sz, shape, yaw=yaw, folder="Vehicles", tags=("ego", "sensor"))
        a.static_mesh_component.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
        a.attach_to_actor(ego_actor, "", unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, False)
        return a

    # Roof sensor rack + crossbars
    attach_part("Ego_SensorRack", "Trim", -0.25, 0.0, 1.56, 1.35, 1.12, 0.05)
    attach_part("Ego_RailL", "Metal", -0.25, 0.52, 1.50, 1.30, 0.06, 0.08)
    attach_part("Ego_RailR", "Metal", -0.25, -0.52, 1.50, 1.30, 0.06, 0.08)
    # Prominent spinning roof LiDAR tower + glowing cyan ring
    attach_part("Ego_LidarMount", "Trim", -0.25, 0.0, 1.68, 0.50, 0.50, 0.14, "Cylinder")
    attach_part("Ego_LidarDrum", "Metal", -0.25, 0.0, 1.86, 0.34, 0.34, 0.22, "Cylinder")
    attach_part("Ego_LidarCap", "Trim", -0.25, 0.0, 1.98, 0.36, 0.36, 0.04, "Cylinder")
    attach_part("Ego_LidarCyanRing", "Cyan", -0.25, 0.0, 1.90, 0.37, 0.37, 0.04, "Cylinder")
    # Front stereo camera bar (top of windshield)
    attach_part("Ego_StereoCamBar", "Trim", 0.38, 0.0, 1.62, 0.18, 0.90, 0.10)
    attach_part("Ego_StereoLensL", "Cyan", 0.48, 0.28, 1.62, 0.03, 0.09, 0.07, "Cylinder")
    attach_part("Ego_StereoLensR", "Cyan", 0.48, -0.28, 1.62, 0.03, 0.09, 0.07, "Cylinder")
    # Side wing mirror cameras / ultrasonic pods
    attach_part("Ego_SideCamL", "Trim", 0.65, 1.02, 1.08, 0.22, 0.14, 0.12)
    attach_part("Ego_SideCamR", "Trim", 0.65, -1.02, 1.08, 0.22, 0.14, 0.12)
    # Front bumper mmWave radar + glowing cyan autonomous mode bar
    attach_part("Ego_FrontRadar", "Trim", 2.24, 0.0, 0.50, 0.08, 0.52, 0.16)
    attach_part("Ego_FrontCyanBar", "Cyan", 2.25, 0.0, 0.66, 0.04, 1.15, 0.04)
    # Rear camera + warning strip
    attach_part("Ego_RearCam", "Trim", -1.90, 0.0, 1.56, 0.14, 0.28, 0.10)
    attach_part("Ego_RearAmberBar", "Amber", -0.82, 0.0, 1.62, 0.10, 0.85, 0.04)

    # Trailing Third-Person Perspective (TPP) camera attached to Ego_Intersection
    global HERO_TPP_CAM
    tpp_loc = unreal.Vector((x - 7.8 * c) * 100.0, (y - 7.8 * s) * 100.0, 290.0)
    tpp = eas.spawn_actor_from_class(unreal.CameraActor, tpp_loc, unreal.Rotator(0.0, -10.0, yaw))
    tpp.set_actor_label("Cam_TPP_Ego")
    tpp.get_component_by_class(unreal.CameraComponent).set_editor_property("field_of_view", 78.0)
    tpp.get_editor_property("root_component").set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
    tpp.attach_to_actor(ego_actor, "", unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, unreal.AttachmentRule.KEEP_WORLD, False)
    tag_actor(tpp, "Cameras", ("tpp", "ego"))
    HERO_TPP_CAM = tpp


def build_road_hazards_and_signals():
    """Add real 3D road features requested for MGSC 2026:
    1) 3D Ramp / Tanjakan (+2.8 m elevation) + guardrails on North corridor (y = +90 m)
    2) Speed bumps (polisi tidur) yellow-black strips on main road
    3) Potholes (lubang jalan) dark asphalt patches
    4) Glowing Red/Amber/Green traffic signal bulbs at main (0,0) intersection
    """
    # 1. 3D Ramp / Tanjakan on y = +90.0 (x = -15 -> +75, width = 14 m, peak height = 2.8 m)
    ry = 90.0
    # Ramp Up (x = -15 -> +15, length = 30 m, rise = 2.8 m -> pitch = 5.33 deg)
    ramp_pitch = math.degrees(math.atan2(2.8, 30.0))
    part("Ramp_Up", "Asphalt", 0.0, ry, 1.40, 30.2, 13.8, 0.35, pitch=ramp_pitch, folder="RoadHazards", tags=("ramp",))
    # Flat Bridge Deck (x = +15 -> +45, z = 2.8 m)
    part("Ramp_Deck", "Asphalt", 30.0, ry, 2.80, 30.4, 13.8, 0.35, folder="RoadHazards", tags=("ramp",))
    # Ramp Down (x = +45 -> +75, length = 30 m, slope down)
    part("Ramp_Down", "Asphalt", 60.0, ry, 1.40, 30.2, 13.8, 0.35, pitch=-ramp_pitch, folder="RoadHazards", tags=("ramp",))
    # Concrete side guardrails along the ramp deck
    for s in (-1, 1):
        part(f"Ramp_Rail_{s}", "Concrete", 30.0, ry + s * 6.9, 3.45, 30.4, 0.35, 1.0, folder="RoadHazards")
        part(f"Ramp_PierA_{s}", "Concrete", 16.0, ry + s * 5.8, 1.35, 1.4, 1.4, 2.7, folder="RoadHazards")
        part(f"Ramp_PierB_{s}", "Concrete", 44.0, ry + s * 5.8, 1.35, 1.4, 1.4, 2.7, folder="RoadHazards")

    # 2. Speed Bumps (Polisi Tidur) across eastbound & westbound lanes on main road
    for bi, bx in enumerate((-42.0, 22.0)):
        for k in range(6):
            sy = -6.0 + k * 2.4
            col = "PaintYellow" if k % 2 == 0 else "Trim"
            part(f"SpeedBump_{bi}_{k}", col, bx, sy, 0.08, 0.85, 2.35, 0.16, folder="RoadHazards", tags=("speed_bump",))

    # 3. Potholes (Lubang Jalan) — dark low patches with rim rings
    for pi, (px, py) in enumerate(((-66.0, -1.75), (16.0, -1.75), (-22.0, 1.75))):
        part(f"Pothole_{pi}", "Tire", px, py, 0.012, 2.1, 1.6, 0.02, shape="Cylinder", folder="RoadHazards", tags=("pothole",))
        part(f"PotholeRim_{pi}", "Concrete", px, py, 0.008, 2.35, 1.85, 0.015, shape="Cylinder", folder="RoadHazards", tags=("pothole",))

    # 4. Glowing Traffic Signal Bulbs at main (0, 0) intersection (Red / Amber / Green)
    global SIGNAL_RED_ACTORS, SIGNAL_GREEN_ACTORS
    SIGNAL_RED_ACTORS = []
    SIGNAL_GREEN_ACTORS = []
    for sx in (1, -1):
        for sy in (1, -1):
            bx, by = sx * (HW + 1.0), sy * (HW + 1.0)
            r_bulb = part(f"SigRed_{sx}_{sy}", "TailRed", bx + (-0.3 if sx < 0 else 0.3), by, 5.15, 0.38, 0.38, 0.38, shape="Sphere", folder="RoadHazards", tags=("signal",))
            a_bulb = part(f"SigAmb_{sx}_{sy}", "Amber", bx + (-0.3 if sx < 0 else 0.3), by, 4.70, 0.34, 0.34, 0.34, shape="Sphere", folder="RoadHazards", tags=("signal",))
            g_bulb = part(f"SigGrn_{sx}_{sy}", "GreenLamp", bx + (-0.3 if sx < 0 else 0.3), by, 4.25, 0.38, 0.38, 0.38, shape="Sphere", folder="RoadHazards", tags=("signal",))
            if (sx < 0 and sy < 0) or (sx > 0 and sy > 0):
                SIGNAL_RED_ACTORS.append(r_bulb)
            else:
                SIGNAL_GREEN_ACTORS.append(g_bulb)


def build_scenarios():
    # Single clean hero experimental autonomous vehicle with full LiDAR/Camera/Radar suite + TPP camera
    global HERO_EGO, SCN_PED_CROSS, SCN_PED_CROSS_2
    HERO_EGO = ego("Ego_Intersection", -115.0, -1.75, 0.0, tags=("ego", "scenario_c1", "scenario_c2"))
    upgrade_hero_ego_sensors(HERO_EGO, -115.0, -1.75, 0.0)
    city_bus_stop("BusStop_C2", -29, -(HW + 1.9), 0)

    # 3 realistic obstacles along Ego's lane (y = -1.75) for Overtake / Avoidance demos
    city_cone("Obs_Cone_0", -85.0, -2.25)
    city_cone("Obs_Cone_1", -84.0, -1.35)
    spawn_prop("Obs_Barricade_1", PROP_PATHS["barricade"], -55.0, -1.75, yaw=90.0, scale=1.0, folder="Props", tags=("obstacle",))
    car("Obs_Stalled_Car", 35.0, -1.75, 0.0, "Building", True, folder="Vehicles", tags=("obstacle",))

    # Add 3D ramp/tanjakan, speed bumps, potholes, and glowing traffic light bulbs
    build_road_hazards_and_signals()

    # 2 lightweight crossing pedestrians at the main intersection zebra crosswalk
    SCN_PED_CROSS = person("Scn_Ped_Crossing_A", -9.5, -8.5, 90.0, tags=("scenario_c1",))
    SCN_PED_CROSS_2 = person("Scn_Ped_Crossing_B", 9.5, 8.5, -90.0, tags=("scenario_c1",))


def build_people(rng):
    # Intentionally empty: zero pedestrians for ultra-clean, fast MATLAB/Simulink map
    return


def set_actor_movable(a):
    try:
        rc = a.get_editor_property("root_component")
        if rc:
            rc.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
        for c in a.get_components_by_class(unreal.SceneComponent):
            c.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
    except Exception:
        pass


def key_linear_transform(seq, actor, start_loc_cm, end_loc_cm, rot, end_frame):
    set_actor_movable(actor)
    binding = seq.add_possessable(actor)
    track = binding.add_track(unreal.MovieScene3DTransformTrack)
    section = track.add_section()
    section.set_range(0, end_frame)
    channels = section.get_all_channels()
    # Channels order: LocX, LocY, LocZ, RotRoll, RotPitch, RotYaw, ScaleX, ScaleY, ScaleZ
    svals = (start_loc_cm.x, start_loc_cm.y, start_loc_cm.z, rot.roll, rot.pitch, rot.yaw, 1.0, 1.0, 1.0)
    evals = (end_loc_cm.x, end_loc_cm.y, end_loc_cm.z, rot.roll, rot.pitch, rot.yaw, 1.0, 1.0, 1.0)
    f0 = unreal.FrameNumber(0)
    f1 = unreal.FrameNumber(end_frame)
    interp = unreal.MovieSceneKeyInterpolation.LINEAR
    for ch, sv, ev in zip(channels, svals, evals):
        try:
            ch.add_key(f0, sv, interpolation=interp)
            ch.add_key(f1, ev, interpolation=interp)
        except Exception:
            pass


def key_waypoints_transform(seq, actor, waypoints, end_frame):
    """Keyframe smooth waypoints: list of (frame, x_m, y_m, z_cm, yaw_deg)."""
    set_actor_movable(actor)
    binding = seq.add_possessable(actor)
    track = binding.add_track(unreal.MovieScene3DTransformTrack)
    section = track.add_section()
    section.set_range(0, end_frame)
    channels = section.get_all_channels()
    interp = unreal.MovieSceneKeyInterpolation.AUTO
    for (fr, xm, ym, z_cm, yaw_deg) in waypoints:
        vals = (xm * 100.0, ym * 100.0, z_cm, 0.0, 0.0, yaw_deg, 1.0, 1.0, 1.0)
        fn = unreal.FrameNumber(int(fr))
        for ch, v in zip(channels, vals):
            try:
                ch.add_key(fn, v, interpolation=interp)
            except Exception:
                pass


def build_traffic_sequence():
    """Create auto-playing looping LevelSequence so cars & crossing ped move live on Play!"""
    seq_dir = "/Game/Maps"
    seq_name = "Seq_CityTraffic"
    seq_path = f"{seq_dir}/{seq_name}"
    if eal.does_asset_exist(seq_path):
        eal.delete_asset(seq_path)
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    seq = tools.create_asset(seq_name, seq_dir, unreal.LevelSequence, unreal.LevelSequenceFactoryNew())
    if not seq:
        unreal.log_warning("[City] failed to create LevelSequence")
        return
    fps = 30
    duration_s = 12.0
    end_frame = int(fps * duration_s)
    seq.set_display_rate(unreal.FrameRate(fps, 1))
    seq.set_playback_start(0)
    seq.set_playback_end(end_frame)

    animated = 0
    for (v, x0, y0, x1, y1, yaw) in MOVING_TRAFFIC:
        loc = v.get_actor_location()
        rot = v.get_actor_rotation()
        end_loc = unreal.Vector(x1 * 100.0, y1 * 100.0, loc.z)
        try:
            key_linear_transform(seq, v, loc, end_loc, rot, end_frame)
            animated += 1
        except Exception as e:
            unreal.log_warning(f"[City] anim skipped for {v.get_actor_label()}: {e}")

    # Hero ego test car performs smooth S-curve overtake around cones (-85) & barricade (-55) then merges back!
    if HERO_EGO is not None:
        z_cm = HERO_EGO.get_actor_location().z
        wps = [
            (0,   -115.0, -1.75, z_cm,   0.0),
            (60,   -98.0, -1.75, z_cm,  -3.0),
            (110,  -85.0, -4.95, z_cm,  -8.0),
            (170,  -68.0, -5.25, z_cm,   0.0),
            (240,  -50.0, -5.25, z_cm,   2.0),
            (300,  -33.0, -2.10, z_cm,   6.0),
            (360,  -22.0, -1.75, z_cm,   0.0),
        ]
        try:
            key_waypoints_transform(seq, HERO_EGO, wps, end_frame)
            animated += 1
        except Exception as e:
            unreal.log_warning(f"[City] ego anim skipped: {e}")

    # Animate 2 crossing pedestrians walking across the main intersection zebra crosswalk
    for ped_actor, end_y in ((globals().get("SCN_PED_CROSS"), 7.5), (globals().get("SCN_PED_CROSS_2"), -7.5)):
        if ped_actor is not None:
            loc = ped_actor.get_actor_location()
            rot = ped_actor.get_actor_rotation()
            end_loc = unreal.Vector(loc.x, end_y * 100.0, loc.z)
            try:
                key_linear_transform(seq, ped_actor, loc, end_loc, rot, end_frame)
                animated += 1
            except Exception as e:
                unreal.log_warning(f"[City] ped anim skipped: {e}")

    # Bind Camera Cut Track to Cam_TPP_Ego so pressing Play automatically follows the car in TPP!
    if globals().get("HERO_TPP_CAM") is not None:
        try:
            cam_binding = seq.add_possessable(HERO_TPP_CAM)
            cam_cut_track = seq.add_track(unreal.MovieSceneCameraCutTrack)
            cam_cut_sec = cam_cut_track.add_section()
            cam_cut_sec.set_range(0, end_frame)
            cam_binding_id = unreal.MovieSceneObjectBindingID()
            cam_binding_id.set_editor_property("guid", cam_binding.get_id())
            cam_cut_sec.set_camera_binding_id(cam_binding_id)
            unreal.log("[City] Camera Cut Track locked to Cam_TPP_Ego")
        except Exception as e:
            unreal.log_warning(f"[City] Camera Cut Track skipped: {e}")

    eal.save_loaded_asset(seq)

    # Remove old LevelSequenceActor if any, then spawn looping auto-play actor
    for a in eas.get_all_level_actors():
        if a.get_actor_label() == "SeqActor_CityTraffic":
            eas.destroy_actor(a)
    seq_actor = eas.spawn_actor_from_class(unreal.LevelSequenceActor, unreal.Vector(0, 0, 0), unreal.Rotator(0, 0, 0))
    seq_actor.set_actor_label("SeqActor_CityTraffic")
    seq_actor.set_sequence(seq)
    settings = seq_actor.get_editor_property("playback_settings")
    settings.set_editor_property("auto_play", True)
    loop_cfg = settings.get_editor_property("loop_count")
    loop_cfg.set_editor_property("value", -1)
    settings.set_editor_property("loop_count", loop_cfg)
    seq_actor.set_editor_property("playback_settings", settings)
    tag_actor(seq_actor, "Lighting")
    unreal.log(f"[City] created auto-play loop sequence {seq_path} animating {animated} actors")


def build_cameras():
    for a in eas.get_all_level_actors():
        if a.get_actor_label().startswith("Cam_"):
            eas.destroy_actor(a)
    for label, loc, rot in (
        ("Cam_TopDown", (0, 0, 420), (0, -90, 0)),
        ("Cam_Overview_City", (-230, -230, 115), (0, -20, 45)),
        ("Cam_Chase_C1C2", (-125, -1.75, 3.2), (0, -6, 0)),
        ("Cam_Overview_Intersection", (-45, -45, 28), (0, -26, 45)),
        ("Cam_StreetLevel_Hero", (-52, -10.5, 2.2), (0, 5, 18)),
        ("Cam_Chase_C3", (2, -91.75, 3.2), (0, -6, 0)),
        ("Cam_Chase_C4", (91.75, 2, 3.2), (0, -6, 90)),
        ("Cam_Chase_C5", (-88, 88.25, 3.2), (0, -6, 0)),
    ):
        cam = eas.spawn_actor_from_class(unreal.CameraActor, unreal.Vector(loc[0] * 100, loc[1] * 100, loc[2] * 100), unreal.Rotator(*rot))
        cam.set_actor_label(label)
        tag_actor(cam, "Cameras")


def city_weather(preset):
    presets = {
        "clear": ((0, -26, 42), 11.0, 0.0045, False, 0.20, 1.15, (255, 240, 218)),
        "golden": ((0, -12, 52), 9.0, 0.008, True, 0.15, 0.9, (255, 200, 145)),
        "night": ((0, -30, 200), 0.008, 0.003, False, -0.8, 0.1, (165, 195, 255)),
        "rain": ((0, -48, 30), 3.2, 0.025, True, 0.05, 0.72, (205, 218, 235)),
        "night_rain": ((0, -30, 200), 0.008, 0.015, True, -0.85, 0.12, (150, 180, 235)),
        "fog": ((0, -32, 30), 4.0, 0.22, True, 0.1, 0.7, (220, 226, 232)),
        "glare": ((0, -5, 180), 13.0, 0.005, False, 0.05, 1.0, (255, 225, 185)),
    }
    if preset not in presets:
        unreal.log_warning(f"[City] unknown weather preset '{preset}', using 'clear'")
        preset = "clear"
    rot, intensity, density, volumetric, ev_bias, sky_int, sun_rgb = presets[preset]
    wet = preset in ("rain", "night_rain")
    night = preset in ("night", "night_rain")
    dim = night or preset in ("rain", "fog", "golden")
    sun = find("sun")[0]
    sc = sun.get_component_by_class(unreal.DirectionalLightComponent)
    sun.set_actor_rotation(unreal.Rotator(*rot), False)
    sc.set_editor_property("intensity", intensity)
    sc.set_editor_property("light_color", unreal.Color(sun_rgb[0], sun_rgb[1], sun_rgb[2], 255))
    fog = find("heightfog")[0].get_component_by_class(unreal.ExponentialHeightFogComponent)
    fog.set_editor_property("fog_density", density)
    fog.set_editor_property("enable_volumetric_fog", volumetric)
    for a in find("lamp"):
        a.get_component_by_class(unreal.SpotLightComponent).set_editor_property("intensity", 4800.0 if night else (1800.0 if preset == "golden" else 0.0))
    for a in find("road"):
        a.static_mesh_component.set_material(0, mat("AsphaltWet" if wet else "Asphalt"))
    for a in find("headlight"):
        a.get_component_by_class(unreal.SpotLightComponent).set_editor_property("intensity", 14000.0 if dim else 0.0)
    try:
        sky = find("skylight")[0].get_component_by_class(unreal.SkyLightComponent)
        sky.set_editor_property("intensity", sky_int)
    except Exception:
        pass
    try:
        ppv = find("ppv")[0]
        pps = ppv.get_editor_property("settings")
        pps.set_editor_property("override_auto_exposure_bias", True)
        pps.set_editor_property("auto_exposure_bias", ev_bias)
        ppv.set_editor_property("settings", pps)
    except Exception:
        pass
    unreal.log(f"[City] weather = {preset}")


def build_city():
    rng = random.Random(7)
    G["clear"]()
    mesh_assets()
    steps = (
        ("environment", build_city_environment),
        ("ground", build_ground),
        ("markings", build_markings),
        ("street furniture", build_street_furniture),
        ("blocks", lambda: build_blocks(rng)),
        ("skyline", lambda: build_skyline(rng)),
        ("scenarios", build_scenarios),
        ("traffic", lambda: build_traffic(rng)),
        ("people", lambda: build_people(rng)),
        ("traffic sequence", build_traffic_sequence),
        ("cameras", build_cameras),
    )
    with unreal.ScopedSlowTask(len(steps) + 1, "Building AAA compact city") as task:
        task.make_dialog(True)
        for label, fn in steps:
            task.enter_progress_frame(1, label)
            fn()
        task.enter_progress_frame(1, "weather")
        city_weather("clear")
    unreal.log(f"[City] built {len(find(G['TAG']))} actors")


def open_city_level():
    les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    if eal.does_asset_exist(LEVEL):
        les.load_level(LEVEL)
    else:
        les.new_level(LEVEL)
    return les


args = sys.argv[1:]
if args and args[0] == "weather" and len(args) > 1:
    city_weather(args[1])
else:
    les = open_city_level()
    build_city()
    ok = les.save_current_level()
    unreal.log(f"[City] saved level {LEVEL}: {ok}")
    try:
        unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).set_level_viewport_camera_info(unreal.Vector(-5200, -1050, 220), unreal.Rotator(0, 5, 18))
    except Exception:
        pass
