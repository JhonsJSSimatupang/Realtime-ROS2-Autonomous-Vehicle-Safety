import unreal

out = []
eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
cls = unreal.EditorAssetLibrary.load_blueprint_class("/Game/CitySampleCrowd/Blueprints/BP_CrowdCharacter")
out.append(f"class={cls}")
for old in [x for x in eas.get_all_level_actors() if x.get_actor_label() == "PROBE_Crowd"]:
    eas.destroy_actor(old)
a = eas.spawn_actor_from_class(cls, unreal.Vector(-1000, -900, 20), unreal.Rotator(0, 0, 90))
a.set_actor_label("PROBE_Crowd")
out.append(f"actor={a}")
for c in a.get_components_by_class(unreal.ActorComponent):
    extra = ""
    if isinstance(c, unreal.SkeletalMeshComponent):
        m = c.get_editor_property("skeletal_mesh_asset") if hasattr(c, "get_skeletal_mesh_asset") or True else None
        try:
            extra = f" mesh={c.get_skeletal_mesh_asset()} animmode={c.get_editor_property('animation_mode')} anim_class={c.get_editor_property('anim_class')}"
        except Exception as e:
            extra = f" err={e}"
    out.append(f"comp {c.get_name()} {c.get_class().get_name()}{extra}")
cdo = unreal.get_default_object(cls)
names = []
for n in dir(a):
    if n.startswith("_"):
        continue
    try:
        v = a.get_editor_property(n)
        names.append(f"prop {n} = {str(v)[:160]}")
    except Exception:
        pass
out += names[:400]
funcs = []
for n in dir(a):
    if n.startswith("_"):
        continue
    try:
        if callable(getattr(a, n)):
            funcs.append(n)
    except Exception:
        pass
out.append("funcs=" + ",".join(f for f in funcs if any(k in f.lower() for k in ("random", "build", "update", "apply", "load", "definition", "character", "outfit", "anim"))))
with open("C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/probe_crowd.txt", "w", encoding="utf-8") as fh:
    fh.write("\n".join(out))
unreal.log("[PROBE] crowd done")
