import sys, runpy, unreal
les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
for a in eas.get_all_level_actors():
    if a.get_actor_label().startswith("PROBE_"):
        eas.destroy_actor(a)
les.load_level("/Game/Maps/CollisionAvoidance")
here = __file__.rsplit("\\", 1)[0].rsplit("/", 1)[0]
sys.argv = [here + "/build_scene.py"]
runpy.run_path(here + "/build_scene.py", run_name="__main__")
les.save_current_level()
n = sum(1 for a in eas.get_all_level_actors() if "Crowd" in a.get_class().get_name())
unreal.log(f"[RUN] done, crowd actors = {n}")
