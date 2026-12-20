import math
import random
import unreal

MESH_DIR = "/Game/CollisionAvoidance/Meshes"
Prim = unreal.GeometryScript_Primitives
Edit = unreal.GeometryScript_MeshEdits
Xf = unreal.GeometryScript_MeshTransforms
Nrm = unreal.GeometryScript_Normals
Mdl = unreal.GeometryScript_MeshModeling
Dfm = unreal.GeometryScript_MeshDeformers
Qry = getattr(unreal, "GeometryScript_MeshQueries", None)
NewAsset = unreal.GeometryScript_NewAssetUtils
Mats = unreal.GeometryScript_Materials
Bool = getattr(unreal, "GeometryScript_MeshBooleans", None)
CENTER = unreal.GeometryScriptPrimitiveOriginMode.CENTER
BASE = unreal.GeometryScriptPrimitiveOriginMode.BASE


def tf(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0, sx=1.0, sy=1.0, sz=1.0):
    return unreal.Transform(location=unreal.Vector(x, y, z), rotation=unreal.Rotator(roll, pitch, yaw), scale=unreal.Vector(sx, sy, sz))


def bounds(mesh):
    if Qry is None:
        return None
    try:
        return Qry.get_mesh_bounding_box(mesh)
    except Exception:
        return None


class Mesh:
    def __init__(self, materials):
        self.materials = materials
        self.mesh = unreal.DynamicMesh()
        Mats.enable_material_i_ds(self.mesh)

    def opts(self, mat):
        o = unreal.GeometryScriptPrimitiveOptions()
        o.set_editor_property("material_id", self.materials.index(mat))
        o.set_editor_property("polygroup_mode", unreal.GeometryScriptPrimitivePolygroupMode.PER_FACE)
        return o

    def tmp(self):
        m = unreal.DynamicMesh()
        Mats.enable_material_i_ds(m)
        return m

    def merge(self, m, t=None):
        Edit.append_mesh(self.mesh, m, t or tf())

    def bevel(self, m, dist, subdiv=2):
        o = unreal.GeometryScriptMeshBevelOptions()
        o.set_editor_property("bevel_distance", dist)
        o.set_editor_property("subdivisions", subdiv)
        o.set_editor_property("round_weight", 1.0)
        o.set_editor_property("infer_material_id", True)
        try:
            Mdl.apply_mesh_polygroup_bevel(m, o)
        except Exception as e:
            unreal.log_warning(f"[GEN] bevel skipped: {e}")

    def box(self, mat, x, y, z, dx, dy, dz, yaw=0.0, roll=0.0, pitch=0.0, bevel=0.0, arches=None):
        if bevel or arches:
            m = self.tmp()
            Prim.append_box(m, self.opts(mat), tf(x, y, z), dx, dy, dz, 0, 0, 0, CENTER)
            if bevel:
                self.bevel(m, bevel)
            if arches:
                self.cut(m, arches)
            self.merge(m, tf(roll=roll, pitch=pitch, yaw=yaw))
        else:
            Prim.append_box(self.mesh, self.opts(mat), tf(x, y, z, roll, pitch, yaw), dx, dy, dz, 0, 0, 0, CENTER)

    def cyl(self, mat, x, y, z, r, h, axis="z", steps=20, top=None):
        rot = {"z": (0, 0, 0), "y": (90, 0, 0), "x": (0, 90, 0)}[axis]
        if top is None:
            Prim.append_cylinder(self.mesh, self.opts(mat), tf(x, y, z, *rot), r, h, steps, 0, True, CENTER if axis != "z" else BASE)
        else:
            Prim.append_cone(self.mesh, self.opts(mat), tf(x, y, z, *rot), r, top, h, steps, 1, True, BASE)

    def sphere(self, mat, x, y, z, r, sx=1.0, sy=1.0, sz=1.0, noise=0.0, freq=0.01, seed=0, steps=(12, 18)):
        m = self.tmp()
        Prim.append_sphere_lat_long(m, self.opts(mat), tf(sx=sx, sy=sy, sz=sz), r, steps[0], steps[1], CENTER)
        if noise:
            layer = unreal.GeometryScriptPerlinNoiseLayerOptions()
            layer.set_editor_property("magnitude", noise)
            layer.set_editor_property("frequency", freq)
            layer.set_editor_property("random_seed", seed)
            po = unreal.GeometryScriptPerlinNoiseOptions()
            po.set_editor_property("base_layer", layer)
            po.set_editor_property("apply_along_normal", True)
            po.set_editor_property("empty_behavior", unreal.GeometryScriptEmptySelectionBehavior.FULL_MESH_SELECTION)
            try:
                Dfm.apply_perlin_noise_to_mesh2(m, unreal.GeometryScriptMeshSelection(), po)
            except Exception as e:
                unreal.log_warning(f"[GEN] noise skipped: {e}")
        self.merge(m, tf(x, y, z))

    def capsule(self, mat, x, y, z, r, length, roll=0.0, pitch=0.0, yaw=0.0):
        Prim.append_capsule(self.mesh, self.opts(mat), tf(x, y, z, roll, pitch, yaw), r, length, 4, 12, 0, BASE)

    def cut(self, m, tools_spec):
        if Bool is None:
            return
        for (tx, ty, tz, r, length, tool_mat) in tools_spec:
            tool = self.tmp()
            Prim.append_cylinder(tool, self.opts(tool_mat), tf(roll=90), r, length, 32, 0, True, CENTER)
            try:
                Bool.apply_mesh_boolean(m, tf(), tool, tf(tx, ty, tz), unreal.GeometryScriptBooleanOperation.SUBTRACT, unreal.GeometryScriptMeshBooleanOptions())
            except Exception as e:
                unreal.log_warning(f"[GEN] boolean skipped: {e}")
                return

    def profile(self, mat, pts, width, y=0.0, bevel=0.0, z=0.0, x=0.0, arches=None):
        m = self.tmp()
        verts = [unreal.Vector2D(px, pz) for px, pz in pts]
        Prim.append_simple_extrude_polygon(m, self.opts(mat), tf(), verts, width, 0, True, BASE)
        Xf.transform_mesh(m, tf(roll=90))
        b = bounds(m)
        if b is not None and b.max.z <= 0.5:
            Xf.transform_mesh(m, tf(roll=180))
            b = bounds(m)
        cy = (b.min.y + b.max.y) / 2 if b is not None else -width / 2
        Xf.translate_mesh(m, unreal.Vector(x, y - cy, z))
        if bevel:
            self.bevel(m, bevel, 3)
        if arches:
            self.cut(m, arches)
        self.merge(m)

    def sweep(self, mat, path, r, steps=10):
        circle = [unreal.Vector2D(r * math.cos(2 * math.pi * i / steps), r * math.sin(2 * math.pi * i / steps)) for i in range(steps)]
        Prim.append_simple_swept_polygon(self.mesh, self.opts(mat), tf(), circle, [unreal.Vector(*p) for p in path], False, True, 1.0, 1.0, 0.0, 1.0)

    def save(self, name, mat_lookup):
        so = unreal.GeometryScriptSplitNormalsOptions()
        so.set_editor_property("split_by_opening_angle", True)
        so.set_editor_property("opening_angle_deg", 40.0)
        try:
            Nrm.compute_split_normals(self.mesh, so, unreal.GeometryScriptCalculateNormalsOptions())
        except Exception as e:
            unreal.log_warning(f"[GEN] normals skipped: {e}")
        path = f"{MESH_DIR}/SM_{name}"
        if unreal.EditorAssetLibrary.does_asset_exist(path):
            unreal.EditorAssetLibrary.delete_asset(path)
        opts = unreal.GeometryScriptCreateNewStaticMeshAssetOptions()
        opts.set_editor_property("enable_recompute_normals", False)
        opts.set_editor_property("enable_collision", False)
        result = NewAsset.create_new_static_mesh_asset_from_mesh(self.mesh, path, opts)
        sm = result[0] if isinstance(result, tuple) else result
        if sm is None:
            sm = unreal.load_asset(path)
        slots = [unreal.StaticMaterial(material_interface=mat_lookup(n), material_slot_name=unreal.Name(n)) for n in self.materials]
        sm.set_editor_property("static_materials", slots)
        unreal.EditorAssetLibrary.save_loaded_asset(sm)
        return path + "." + f"SM_{name}"


CAR_MATS = ["CarWhite", "Glass", "Trim", "Tire", "Metal", "Cyan", "TailRed", "Lamp"]


def wheel_set(m, positions, r, w, rim=0.62):
    for x, y in positions:
        m.cyl("Tire", x, y, r, r, w, "y", 24)
        m.cyl("Metal", x, y + (w / 2 + 0.5) * (1 if y > 0 else -1), r, r * rim, 2.0, "y", 18)


def gen_crossover(mat_lookup):
    m = Mesh(CAR_MATS)
    body = [(-222, 32), (222, 32), (226, 58), (223, 82), (200, 96), (120, 103), (42, 107), (-206, 107), (-222, 96), (-226, 62)]
    arches = [(138, 0, 36, 44, 260, "Trim"), (-138, 0, 36, 44, 260, "Trim")]
    m.profile("CarWhite", body, 184, bevel=10, arches=arches)
    cabin = [(-206, 106), (40, 106), (-26, 146), (-168, 149), (-206, 125)]
    m.profile("Glass", cabin, 168)
    m.box("CarWhite", -97, 0, 150, 140, 162, 5, bevel=2)
    m.box("Trim", -97, 76, 154, 120, 4, 4)
    m.box("Trim", -97, -76, 154, 120, 4, 4)
    m.box("CarWhite", -60, 84, 127, 10, 3, 42)
    m.box("CarWhite", -60, -84, 127, 10, 3, 42)
    m.profile("Trim", [(-226, 24), (226, 24), (226, 44), (-226, 44)], 188, arches=arches)
    m.box("Cyan", 224, 0, 86, 3, 150, 3.5)
    m.box("Lamp", 222, 62, 80, 4, 36, 8)
    m.box("Lamp", 222, -62, 80, 4, 36, 8)
    m.box("Trim", 226, 0, 52, 3, 70, 16)
    m.box("TailRed", -224, 0, 98, 3, 160, 5)
    m.cyl("Trim", -40, 0, 151, 22, 8)
    m.cyl("Trim", -40, 0, 159, 15, 14, steps=24)
    m.box("Cyan", -40, 0, 167, 30, 30, 1)
    for sy in (1, -1):
        m.box("Trim", 40, sy * 98, 102, 16, 14, 12, bevel=2)
        m.box("Glass", 48, sy * 98, 102, 2, 8, 6)
    wheel_set(m, [(138, 80), (138, -80), (-138, 80), (-138, -80)], 36, 24)
    return m.save("Ego", mat_lookup)


def gen_sedan(mat_lookup):
    m = Mesh(CAR_MATS)
    body = [(-228, 30), (228, 30), (232, 55), (228, 74), (200, 84), (90, 92), (30, 95), (-200, 97), (-228, 88), (-232, 60)]
    arches = [(142, 0, 33, 40, 260, "Trim"), (-140, 0, 33, 40, 260, "Trim")]
    m.profile("CarWhite", body, 178, bevel=10, arches=arches)
    m.profile("Glass", [(-180, 95), (28, 95), (-35, 138), (-130, 140), (-182, 110)], 160)
    m.box("CarWhite", -82, 0, 141, 92, 154, 4, bevel=1.5)
    m.profile("Trim", [(-232, 22), (232, 22), (232, 38), (-232, 38)], 182, arches=arches)
    m.box("Lamp", 229, 60, 72, 4, 38, 9)
    m.box("Lamp", 229, -60, 72, 4, 38, 9)
    m.box("TailRed", -230, 58, 82, 3, 40, 8)
    m.box("TailRed", -230, -58, 82, 3, 40, 8)
    wheel_set(m, [(142, 78), (142, -78), (-140, 78), (-140, -78)], 33, 22)
    return m.save("Sedan", mat_lookup)


def gen_van(mat_lookup, name="Angkot"):
    m = Mesh(CAR_MATS)
    body = [(-215, 30), (215, 30), (218, 60), (210, 95), (175, 120), (140, 175), (-212, 178), (-218, 150), (-219, 60)]
    arches = [(140, 0, 30, 37, 240, "Trim"), (-140, 0, 30, 37, 240, "Trim")]
    m.profile("CarWhite", body, 168, bevel=8, arches=arches)
    m.profile("Glass", [(130, 125), (168, 125), (138, 170), (125, 170)], 158)
    m.profile("Glass", [(-190, 125), (110, 125), (110, 160), (-190, 160)], 170)
    m.box("Metal", -20, 0, 182, 300, 120, 6)
    m.profile("Trim", [(-219, 24), (219, 24), (219, 42), (-219, 42)], 172, arches=arches)
    m.box("Lamp", 216, 55, 82, 4, 30, 12)
    m.box("Lamp", 216, -55, 82, 4, 30, 12)
    m.box("TailRed", -219, 60, 100, 3, 14, 30)
    m.box("TailRed", -219, -60, 100, 3, 14, 30)
    wheel_set(m, [(140, 74), (140, -74), (-140, 74), (-140, -74)], 30, 20)
    return m.save(name, mat_lookup)


def gen_bus(mat_lookup):
    m = Mesh(CAR_MATS)
    arches = [(400, 0, 50, 60, 320, "Trim"), (-380, 0, 50, 60, 320, "Trim")]
    m.box("CarWhite", 0, 0, 175, 1200, 255, 290, bevel=12, arches=arches)
    m.box("Glass", 30, 0, 225, 1080, 258, 100)
    m.box("Glass", 598, 0, 195, 8, 220, 170)
    m.box("Trim", 0, 0, 52, 1205, 258, 44, arches=arches)
    m.box("Lamp", 600, 0, 305, 6, 160, 22)
    m.box("Glass", 420, 129, 150, 110, 2, 230)
    m.box("Glass", -180, 129, 150, 110, 2, 230)
    m.box("TailRed", -601, 90, 90, 4, 20, 40)
    m.box("TailRed", -601, -90, 90, 4, 20, 40)
    m.box("Lamp", 601, 90, 80, 4, 30, 16)
    m.box("Lamp", 601, -90, 80, 4, 30, 16)
    wheel_set(m, [(400, 112), (400, -112), (-380, 112), (-380, -112)], 50, 30)
    return m.save("Bus", mat_lookup)


def gen_truck(mat_lookup):
    m = Mesh(CAR_MATS)
    m.box("CarWhite", 260, 0, 140, 180, 225, 200, bevel=10, arches=[(250, 0, 46, 55, 300, "Trim")])
    m.box("Glass", 351, 0, 190, 4, 195, 80)
    m.box("Glass", 290, 113, 185, 90, 2, 60)
    m.box("Glass", 290, -113, 185, 90, 2, 60)
    m.box("Metal", -90, 0, 228, 520, 235, 250, bevel=3)
    m.box("Trim", 30, 0, 58, 700, 200, 30, arches=[(250, 0, 46, 55, 300, "Trim"), (-180, 0, 46, 55, 300, "Trim"), (-280, 0, 46, 55, 300, "Trim")])
    m.box("Lamp", 352, 80, 78, 4, 30, 14)
    m.box("Lamp", 352, -80, 78, 4, 30, 14)
    m.box("TailRed", -351, 90, 70, 4, 20, 20)
    m.box("TailRed", -351, -90, 70, 4, 20, 20)
    wheel_set(m, [(250, 100), (250, -100), (-180, 100), (-180, -100), (-280, 100), (-280, -100)], 46, 28)
    return m.save("Truck", mat_lookup)


PERSON_MATS = ["Skin", "Cloth", "Trim", "Pants", "Hair"]


def gen_person(mat_lookup):
    m = Mesh(PERSON_MATS)
    for sy in (1, -1):
        m.capsule("Pants", 0, sy * 11, 8, 8, 70)
        m.box("Trim", 6, sy * 11, 4, 26, 10, 8, bevel=2)
        m.capsule("Cloth", 0, sy * 25, 100, 5.5, 45, roll=sy * 8)
        m.sphere("Skin", 0, sy * 27, 96, 5)
    m.capsule("Cloth", 0, 0, 92, 17, 34)
    m.sphere("Skin", 0, 0, 160, 11, 1.0, 0.9, 1.15)
    m.sphere("Hair", -2, 0, 166, 11, 1.0, 0.95, 0.85)
    m.cyl("Skin", 0, 0, 142, 5, 10)
    return m.save("Person", mat_lookup)


def gen_motorcycle(mat_lookup, rider=True):
    m = Mesh(CAR_MATS + PERSON_MATS[:1] + ["Cloth", "Pants"])
    m.cyl("Tire", 68, 0, 30, 30, 12, "y", 24)
    m.cyl("Tire", -68, 0, 30, 30, 12, "y", 24)
    m.cyl("Metal", 68, 0, 30, 16, 13, "y", 16)
    m.cyl("Metal", -68, 0, 30, 16, 13, "y", 16)
    m.profile("CarWhite", [(-90, 45), (55, 45), (80, 75), (40, 95), (-30, 82), (-95, 70)], 30, bevel=3)
    m.box("Trim", -25, 0, 90, 70, 26, 8, bevel=2)
    m.sweep("Metal", [(68, 0, 30), (62, 0, 70), (55, 0, 102)], 2.5)
    m.box("Metal", 52, 0, 104, 4, 62, 3)
    m.box("Lamp", 72, 0, 82, 4, 14, 10)
    m.box("TailRed", -95, 0, 72, 3, 12, 6)
    if rider:
        m.capsule("Pants", -15, 14, 88, 7, 40, pitch=-60)
        m.capsule("Pants", -15, -14, 88, 7, 40, pitch=-60)
        m.capsule("Cloth", -25, 0, 95, 16, 30, pitch=15)
        m.capsule("Cloth", 0, 18, 135, 5, 35, pitch=-55)
        m.capsule("Cloth", 0, -18, 135, 5, 35, pitch=-55)
        m.sphere("Trim", -14, 0, 160, 14, 1.1, 1.0, 1.0)
        m.box("Glass", -2, 0, 160, 3, 18, 8)
    return m.save("Motorcycle" if rider else "MotorcycleParked", mat_lookup)


def gen_bicycle(mat_lookup):
    m = Mesh(CAR_MATS + ["Skin", "Cloth", "Pants"])
    for x in (52, -52):
        m.cyl("Tire", x, 0, 34, 34, 4, "y", 28)
        m.cyl("Metal", x, 0, 34, 4, 5, "y", 8)
    m.sweep("CarWhite", [(-52, 0, 34), (-5, 0, 34), (35, 0, 78), (-30, 0, 78), (-52, 0, 34)], 2.2)
    m.sweep("CarWhite", [(-5, 0, 34), (-30, 0, 85)], 2.2)
    m.sweep("CarWhite", [(52, 0, 34), (38, 0, 95)], 2.2)
    m.box("Trim", -30, 0, 88, 22, 10, 4, bevel=1)
    m.box("Metal", 38, 0, 96, 4, 50, 3)
    m.capsule("Pants", -25, 10, 45, 6, 38, pitch=-10)
    m.capsule("Pants", -25, -10, 45, 6, 38, pitch=10)
    m.capsule("Cloth", -25, 0, 92, 15, 32, pitch=25)
    m.capsule("Cloth", 5, 17, 128, 4.5, 32, pitch=-50)
    m.capsule("Cloth", 5, -17, 128, 4.5, 32, pitch=-50)
    m.sphere("Skin", -8, 0, 158, 11)
    return m.save("Bicycle", mat_lookup)


def gen_tree(mat_lookup, variant):
    rng = random.Random(variant * 31 + 7)
    m = Mesh(["Bark", "Leaf", "Leaf2"])
    if variant < 3:
        h = 300 + variant * 40
        m.cyl("Bark", 0, 0, 0, 20, h, top=8, steps=10)
        for k in range(3):
            a = rng.uniform(0, 360)
            m.capsule("Bark", math.cos(math.radians(a)) * 20, math.sin(math.radians(a)) * 20, h * 0.55, 6, 120, roll=rng.uniform(-35, 35), pitch=rng.uniform(-35, 35))
        for k in range(7):
            a = rng.uniform(0, 2 * math.pi)
            d = rng.uniform(40, 120)
            r = rng.uniform(110, 160)
            m.sphere("Leaf" if k % 2 else "Leaf2", math.cos(a) * d, math.sin(a) * d, h + rng.uniform(40, 200), r, 1.0, 1.0, 0.85, noise=r * 0.28, freq=0.012, seed=variant * 10 + k, steps=(14, 20))
    else:
        h = 950
        m.cyl("Bark", 0, 0, 0, 16, h, top=4, steps=10)
        for k in range(6):
            z = 180 + k * 125
            rb = 260 - k * 36
            mm = m.tmp()
            Prim.append_cone(mm, m.opts("Leaf2" if k % 2 else "Leaf"), tf(), rb, 10, 260, 18, 3, True, BASE)
            layer = unreal.GeometryScriptPerlinNoiseLayerOptions()
            layer.set_editor_property("magnitude", 22.0)
            layer.set_editor_property("frequency", 0.02)
            layer.set_editor_property("random_seed", k + variant)
            po = unreal.GeometryScriptPerlinNoiseOptions()
            po.set_editor_property("base_layer", layer)
            po.set_editor_property("empty_behavior", unreal.GeometryScriptEmptySelectionBehavior.FULL_MESH_SELECTION)
            try:
                Dfm.apply_perlin_noise_to_mesh2(mm, unreal.GeometryScriptMeshSelection(), po)
            except Exception:
                pass
            m.merge(mm, tf(0, 0, z, yaw=k * 23))
    return m.save(f"Tree{variant}", mat_lookup)


def gen_street_lamp(mat_lookup):
    m = Mesh(["Metal", "Lamp", "Concrete"])
    m.cyl("Concrete", 0, 0, 0, 22, 30, steps=12)
    m.cyl("Metal", 0, 0, 30, 11, 740, top=7, steps=12)
    m.sweep("Metal", [(0, 0, 760), (10, 0, 790), (45, 0, 810), (120, 0, 812), (175, 0, 805)], 5.5)
    m.box("Metal", 185, 0, 802, 70, 30, 12, bevel=3)
    m.box("Lamp", 185, 0, 795, 60, 22, 3)
    return m.save("StreetLamp", mat_lookup)


def gen_traffic_light(mat_lookup):
    m = Mesh(["Metal", "Trim", "TailRed", "Amber", "GreenLamp", "Concrete"])
    m.cyl("Concrete", 0, 0, 0, 20, 20, steps=12)
    m.cyl("Metal", 0, 0, 20, 9, 480, top=7, steps=12)
    m.box("Trim", 10, 0, 430, 32, 38, 105, bevel=4)
    for k, (mat, z) in enumerate((("TailRed", 465), ("Amber", 432), ("GreenLamp", 399))):
        m.cyl(mat, 27, 0, z, 11, 3, "x", 16)
        m.box("Trim", 34, 0, z + 12, 16, 26, 2)
    m.box("Trim", -12, 0, 300, 18, 22, 40, bevel=3)
    return m.save("TrafficLight", mat_lookup)


def gen_bus_stop(mat_lookup):
    m = Mesh(["Metal", "Glass", "Trim", "Lamp", "Concrete"])
    m.box("Concrete", 0, 0, 5, 440, 200, 10)
    for x in (-200, 0, 200):
        m.box("Metal", x, -80, 130, 8, 8, 240)
    for x in (-200, 200):
        m.box("Metal", x, 80, 130, 8, 8, 240)
    m.box("Metal", 0, 0, 258, 440, 210, 8, pitch=3, bevel=2)
    m.box("Glass", -100, -80, 130, 190, 2, 220)
    m.box("Glass", 100, -80, 130, 190, 2, 220)
    m.box("Glass", -200, 0, 130, 2, 150, 200)
    m.box("Lamp", 200, 0, 140, 4, 120, 170)
    m.box("Trim", 0, -50, 48, 280, 40, 5, bevel=1)
    return m.save("BusStop", mat_lookup)


def gen_building(mat_lookup, w, d, h, style="office"):
    m = Mesh(["Building", "Glass", "Trim", "Concrete", "Ruko", "Metal", "AngkotBlue"])
    W, D, H = w * 100, d * 100, h * 100
    base = "Ruko" if style == "ruko" else "Building"
    m.box(base, 0, 0, H / 2, W, D, H)
    m.box("Concrete", 0, 0, H + 15, W + 20, D + 20, 30)
    floor_h = 330 if style == "office" else 320
    floors = max(1, int((H - 60) // floor_h))
    for f in range(floors):
        z = 60 + f * floor_h + floor_h * 0.55
        m.box("Trim", 0, 0, 60 + f * floor_h, W + 6, D + 6, 12)
        for axis, length, depth in (("x", W, D), ("y", D, W)):
            n = max(1, int(length // 260))
            step = length / n
            for i in range(n):
                c = -length / 2 + step * (i + 0.5)
                for s in (1, -1):
                    if style == "ruko" and f == 0:
                        if axis == "x":
                            m.box("Metal", c, s * (depth / 2 + 2), 150, step * 0.85, 4, 260)
                        continue
                    gw, gh = (step * 0.62, floor_h * 0.55)
                    if axis == "x":
                        m.box("Glass", c, s * (depth / 2 + 3), z, gw, 6, gh)
                        m.box("Trim", c, s * (depth / 2 + 5), z - gh / 2 - 6, gw + 14, 10, 6)
                    else:
                        m.box("Glass", s * (depth / 2 + 3), c, z, 6, gw, gh)
                        m.box("Trim", s * (depth / 2 + 5), c, z - gh / 2 - 6, 10, gw + 14, 6)
    if style == "ruko":
        for s in (1, -1):
            m.box("AngkotBlue", 0, s * (D / 2 + 80), 300, W * 0.95, 160, 8, roll=s * 10)
        m.box("Metal", 0, 0, H + 80, W * 0.6, 50, 120)
    else:
        m.box("Metal", W * 0.2, D * 0.15, H + 90, 300, 200, 150)
        m.box("Metal", -W * 0.25, -D * 0.2, H + 60, 150, 150, 90)
    key = f"Bld_{style}_{int(w)}x{int(d)}x{int(h * 10)}"
    return m.save(key, mat_lookup)


def gen_cone(mat_lookup):
    m = Mesh(["Cone", "PaintWhite", "Trim"])
    m.box("Trim", 0, 0, 2, 40, 40, 4, bevel=1)
    m.cyl("Cone", 0, 0, 4, 16, 70, top=3, steps=18)
    m.cyl("PaintWhite", 0, 0, 30, 10.5, 14, top=8.5, steps=18)
    return m.save("Cone", mat_lookup)


def gen_barrier(mat_lookup):
    m = Mesh(["Concrete"])
    m.profile("Concrete", [(-30, 0), (30, 0), (30, 8), (14, 26), (9, 85), (-9, 85), (-14, 26), (-30, 8)], 200)
    Xf.transform_mesh(m.mesh, tf(yaw=90))
    return m.save("Barrier", mat_lookup)


def generate(mat_lookup):
    out = {}
    jobs = [
        ("ego", lambda: gen_crossover(mat_lookup)),
        ("car", lambda: gen_sedan(mat_lookup)),
        ("angkot", lambda: gen_van(mat_lookup)),
        ("bus", lambda: gen_bus(mat_lookup)),
        ("truck", lambda: gen_truck(mat_lookup)),
        ("person", lambda: gen_person(mat_lookup)),
        ("motorcycle", lambda: gen_motorcycle(mat_lookup, True)),
        ("motorcycle_parked", lambda: gen_motorcycle(mat_lookup, False)),
        ("bicycle", lambda: gen_bicycle(mat_lookup)),
        ("tree", lambda: [gen_tree(mat_lookup, v) for v in range(4)]),
        ("street_lamp", lambda: gen_street_lamp(mat_lookup)),
        ("traffic_light", lambda: gen_traffic_light(mat_lookup)),
        ("bus_stop", lambda: gen_bus_stop(mat_lookup)),
        ("cone", lambda: gen_cone(mat_lookup)),
        ("barrier", lambda: gen_barrier(mat_lookup)),
    ]
    for kind, job in jobs:
        try:
            out[kind] = job()
            unreal.log(f"[GEN] {kind} ok")
        except Exception as e:
            unreal.log_warning(f"[GEN] {kind} failed: {e}")
    return out
