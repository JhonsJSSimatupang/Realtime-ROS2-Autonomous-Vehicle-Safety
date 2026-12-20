import unreal

out = []
targets = {
    "GeometryScript_NewAssetUtils": None,
    "GeometryScript_Materials": None,
    "GeometryScript_MeshEdits": ["append_mesh", "append_mesh_transformed"],
    "GeometryScript_MeshSubdivide": None,
    "GeometryScript_OpenSubdiv": None,
    "GeometryScript_MeshDeformers": ["apply_perlin_noise_to_mesh2", "apply_iterative_smoothing_to_mesh"],
    "GeometryScript_MeshModeling": ["apply_mesh_polygroup_bevel"],
    "GeometryScript_Normals": ["compute_split_normals", "recompute_normals"],
    "GeometryScript_UVs": ["set_mesh_u_vs_from_box_projection"],
    "GeometryScript_MeshTransforms": ["transform_mesh", "translate_mesh", "scale_mesh"],
    "GeometryScript_Remeshing": None,
}
for cls_name, fns in targets.items():
    cls = getattr(unreal, cls_name, None)
    if cls is None:
        out.append(f"## {cls_name}: MISSING")
        continue
    names = fns or [m for m in dir(cls) if m.startswith(("apply", "append", "create", "set", "remap", "clear", "subdivide", "uniform", "copy", "compact", "enable"))]
    for n in names:
        f = getattr(cls, n, None)
        out.append(f"## {cls_name}.{n}\n{getattr(f, '__doc__', None)}")
for s in ("GeometryScriptPrimitiveOptions", "GeometryScriptCreateNewStaticMeshAssetOptions", "GeometryScriptPerlinNoiseOptions", "GeometryScriptPerlinNoiseLayerOptions", "GeometryScriptIterativeMeshSmoothingOptions", "GeometryScriptMeshBevelOptions", "GeometryScriptSplitNormalsOptions", "GeometryScriptCalculateNormalsOptions", "GeometryScriptPNTessellateOptions"):
    c = getattr(unreal, s, None)
    out.append(f"## STRUCT {s}\n{getattr(c, '__doc__', None)}")
try:
    dm = unreal.DynamicMesh()
    out.append(f"DynamicMesh() ok {dm}")
except Exception as e:
    out.append(f"DynamicMesh() fail {e}")
with open("C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/probe_out.txt", "w", encoding="utf-8") as fh:
    fh.write("\n".join(out))
unreal.log("[PROBE] wrote probe_out 2")
