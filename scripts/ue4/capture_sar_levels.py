"""Render with UE4 -ExecutePythonScript (full editor, no PIE or map saves)."""

import os

import unreal as ue

root = ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir())
if not os.path.basename(os.path.normpath(root)).startswith('SAR_Blocks_'):
    raise RuntimeError('Run only in a SAR_Blocks_ project copy')
lib = ue.EditorLevelLibrary
multi = '-SARMulti' in ue.SystemLibrary.get_command_line().split()
out = os.path.join(root, 'Saved', 'SARMulti' if multi else 'SARPreviews')
os.makedirs(out, exist_ok=True)
cases = (('SAR_Decoys', 'SAR_NearPair', 'SAR_SplitPair', 'SAR_Group') if multi else
         ('SAR_Empty', 'SAR_Inside', 'SAR_Outside', 'SAR_Mixed'))
for case in cases:
    if not lib.load_level('/Game/SAR/' + case):
        raise RuntimeError('Cannot load ' + case)
    start = next(a for a in lib.get_all_level_actors() if isinstance(a, ue.PlayerStart))
    p = start.get_actor_location()
    actor = lib.spawn_actor_from_class(ue.SceneCapture2D, ue.Vector(p.x, p.y, 350),
                                       ue.Rotator(pitch=-10.0))
    camera = actor.get_component_by_class(ue.SceneCaptureComponent2D)
    camera.set_editor_property('capture_every_frame', False)
    camera.set_editor_property('fov_angle', 90.0)
    for suffix, width, height, fmt, source in (
            ('.png', 1280, 720, ue.TextureRenderTargetFormat.RTF_RGBA8,
             ue.SceneCaptureSource.SCS_FINAL_COLOR_LDR),
            ('.hdr', 640, 480, ue.TextureRenderTargetFormat.RTF_RGBA16F,
             ue.SceneCaptureSource.SCS_SCENE_DEPTH)):
        name = case + suffix
        if os.path.isfile(os.path.join(out, name)):
            continue
        target = ue.RenderingLibrary.create_render_target2d(actor, width, height, fmt)
        camera.set_editor_property('texture_target', target)
        camera.set_editor_property('capture_source', source)
        camera.capture_scene()
        ue.RenderingLibrary.export_render_target(actor, target, out, name)
        ue.RenderingLibrary.release_render_target2d(target)
    lib.destroy_actor(actor)
    ue.log('PREVIEW_CHECK ' + case)
