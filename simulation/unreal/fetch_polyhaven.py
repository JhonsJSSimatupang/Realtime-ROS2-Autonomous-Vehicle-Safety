import os
import urllib.request
import unreal

BASE = "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k"
SETS = {"Asphalt": "asphalt_02", "Sidewalk": "concrete_pavement", "Concrete": "rough_concrete", "Grass": "aerial_grass_rock"}
TINT = {"Grass": (0.55, 1.05, 0.35)}
TILE = {"Asphalt": 400.0, "Sidewalk": 200.0, "Concrete": 250.0, "Grass": 600.0}
DIR = "/Game/CollisionAvoidance/PolyHaven"
DEST = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()), "Imports", "polyhaven")
mel = unreal.MaterialEditingLibrary
eal = unreal.EditorAssetLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()
eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


def fetch(asset_id, kind):
    os.makedirs(DEST, exist_ok=True)
    fname = f"{asset_id}_{kind}_2k.jpg"
    path = os.path.join(DEST, fname)
    if not os.path.exists(path) or os.path.getsize(path) < 10000:
        req = urllib.request.Request(f"{BASE}/{asset_id}/{fname}", headers={"User-Agent": "Mozilla/5.0"})
        with urllib.request.urlopen(req, timeout=120) as r, open(path, "wb") as f:
            f.write(r.read())
    unreal.log(f"[PH] {fname} {os.path.getsize(path) // 1024} KB")
    return path


def import_tex(path, name, normal=False, linear=False):
    task = unreal.AssetImportTask()
    task.set_editor_property("filename", path)
    task.set_editor_property("destination_path", DIR)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", True)
    tools.import_asset_tasks([task])
    tex = unreal.load_asset(f"{DIR}/{name}")
    if normal:
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
    elif linear:
        tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_MASKS)
        tex.set_editor_property("srgb", False)
    eal.save_loaded_asset(tex)
    return tex


def build_material(key, tex, wet=False):
    name = f"M_PH_{key}{'Wet' if wet else ''}"
    path = f"{DIR}/{name}"
    if eal.does_asset_exist(path):
        eal.delete_asset(path)
    m = tools.create_asset(name, DIR, unreal.Material, unreal.MaterialFactoryNew())
    wp = mel.create_material_expression(m, unreal.MaterialExpressionWorldPosition, -1200, 0)
    mask = mel.create_material_expression(m, unreal.MaterialExpressionComponentMask, -1000, 0)
    mask.set_editor_property("r", True)
    mask.set_editor_property("g", True)
    mask.set_editor_property("b", False)
    mask.set_editor_property("a", False)
    mel.connect_material_expressions(wp, "", mask, "")
    div = mel.create_material_expression(m, unreal.MaterialExpressionDivide, -800, 0)
    div.set_editor_property("const_b", TILE[key])
    mel.connect_material_expressions(mask, "", div, "A")
    samples = {}
    for i, (slot, sampler) in enumerate((("diff", unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), ("nor", unreal.MaterialSamplerType.SAMPLERTYPE_NORMAL), ("rough", unreal.MaterialSamplerType.SAMPLERTYPE_MASKS))):
        ts = mel.create_material_expression(m, unreal.MaterialExpressionTextureSample, -500, -300 + i * 300)
        ts.set_editor_property("texture", tex[slot])
        ts.set_editor_property("sampler_type", sampler)
        mel.connect_material_expressions(div, "", ts, "UVs")
        samples[slot] = ts
    if wet:
        dark = mel.create_material_expression(m, unreal.MaterialExpressionMultiply, -250, -300)
        dark.set_editor_property("const_b", 0.45)
        mel.connect_material_expressions(samples["diff"], "RGB", dark, "A")
        mel.connect_material_property(dark, "", unreal.MaterialProperty.MP_BASE_COLOR)
        slick = mel.create_material_expression(m, unreal.MaterialExpressionMultiply, -250, 300)
        slick.set_editor_property("const_b", 0.12)
        mel.connect_material_expressions(samples["rough"], "R", slick, "A")
        mel.connect_material_property(slick, "", unreal.MaterialProperty.MP_ROUGHNESS)
    elif key in TINT:
        tint = mel.create_material_expression(m, unreal.MaterialExpressionConstant3Vector, -500, -500)
        t = TINT[key]
        tint.set_editor_property("constant", unreal.LinearColor(t[0], t[1], t[2], 1.0))
        mul = mel.create_material_expression(m, unreal.MaterialExpressionMultiply, -250, -300)
        mel.connect_material_expressions(samples["diff"], "RGB", mul, "A")
        mel.connect_material_expressions(tint, "", mul, "B")
        mel.connect_material_property(mul, "", unreal.MaterialProperty.MP_BASE_COLOR)
        mel.connect_material_property(samples["rough"], "R", unreal.MaterialProperty.MP_ROUGHNESS)
    else:
        mel.connect_material_property(samples["diff"], "RGB", unreal.MaterialProperty.MP_BASE_COLOR)
        mel.connect_material_property(samples["rough"], "R", unreal.MaterialProperty.MP_ROUGHNESS)
    mel.connect_material_property(samples["nor"], "RGB", unreal.MaterialProperty.MP_NORMAL)
    mel.recompile_material(m)
    eal.save_loaded_asset(m)
    unreal.log(f"[PH] material {name} ok")
    return m


def apply_to_scene(mats):
    n = 0
    for a in eas.get_all_level_actors():
        label = a.get_actor_label()
        tags = [str(t) for t in a.get_editor_property("tags")]
        if not isinstance(a, unreal.StaticMeshActor):
            continue
        target = None
        if "road" in tags:
            target = "Asphalt"
        elif "Sidewalk" in label:
            target = "Sidewalk"
        elif label.startswith("Int_Block") or label == "Ground":
            target = "Grass"
        if target and target in mats:
            a.static_mesh_component.set_material(0, mats[target])
            n += 1
    unreal.log(f"[PH] applied to {n} actors")


def run():
    mats = {}
    with unreal.ScopedSlowTask(len(SETS), "Downloading Poly Haven textures") as task:
        task.make_dialog(True)
        for key, asset_id in SETS.items():
            task.enter_progress_frame(1, asset_id)
            try:
                tex = {
                    "diff": import_tex(fetch(asset_id, "diff"), f"T_{key}_D"),
                    "nor": import_tex(fetch(asset_id, "nor_dx"), f"T_{key}_N", normal=True),
                    "rough": import_tex(fetch(asset_id, "rough"), f"T_{key}_R", linear=True),
                }
                mats[key] = build_material(key, tex)
                if key == "Asphalt":
                    mats["AsphaltWet"] = build_material(key, tex, wet=True)
            except Exception as e:
                unreal.log_warning(f"[PH] {key} failed: {e}")
    apply_to_scene(mats)
    unreal.log(f"[PH] done: {sorted(mats)}")


run()
