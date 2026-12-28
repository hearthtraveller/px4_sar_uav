"""UE 4.27 commandlet. Randomize the positive member of each fixed SAR pair."""
import json
import os
import random

import unreal as ue

ROOT = ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir())
LIB = ue.EditorLevelLibrary
BASE = '/Game/FlyingCPP/Maps/FlyingExampleMap'
# East, north in cm relative to PlayerStart. The floor is at UE Z = 100 cm.
LAYOUTS = {
    'A': ((-110, 845), (-135, 1035), 15),
    'B': ((186, 695), (245, 885), -55),
}
REPORT = 'blind_readback.json'
if '-SARBlindCD' in ue.SystemLibrary.get_command_line().split():
    LAYOUTS = {
        'C': ((-97, 848), (-120, 1045), -30),
        'D': ((65, 745), (85, 960), 65),
    }
    REPORT = 'blind_cd_readback.json'


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def origin():
    start, = [a for a in LIB.get_all_level_actors() if isinstance(a, ue.PlayerStart)]
    return start.get_actor_location()


def build():
    check(os.path.basename(os.path.normpath(ROOT)).startswith('SAR_Blocks_'),
          'Use only a SAR_Blocks_ copy')
    report = os.path.join(ROOT, REPORT)
    check(not os.path.exists(report), 'Previous readback exists')
    cases = {}
    for group, (wall, target, yaw) in LAYOUTS.items():
        positive = random.SystemRandom().choice([1, 2])
        for slot in (1, 2):
            name = 'SAR_Blind_' + group + str(slot)
            check(not ue.EditorAssetLibrary.does_asset_exist('/Game/SAR/' + name),
                  'Refusing to overwrite ' + name)
            cases[name] = (wall, target if positive == slot else None, yaw)
    mesh = ue.load_asset('/Game/Mannequin/Character/Mesh/SK_Mannequin')
    cube = ue.load_asset('/Engine/BasicShapes/Cube')
    check(mesh and cube, 'Missing model or cube')
    for name, (wall, target, yaw) in cases.items():
        check(LIB.new_level_from_template('/Game/SAR/' + name, BASE), name)
        p = origin()
        block = LIB.spawn_actor_from_object(cube, ue.Vector(p.x + wall[1], p.y + wall[0], 265))
        block.set_actor_scale3d(ue.Vector(0.2, 1.6, 3.3))
        block.set_actor_label('SAR_Occluder')
        if target:
            model = LIB.spawn_actor_from_object(
                mesh, ue.Vector(p.x + target[1], p.y + target[0], 100),
                ue.Rotator(yaw=float(yaw)))
            model.set_actor_label('SAR_Mannequin_1')
        check(LIB.save_current_level(), 'Cannot save ' + name)
    labels = {}
    for name, (wall, target, yaw) in cases.items():
        check(LIB.load_level('/Game/SAR/' + name), name)
        p = origin()
        actors = LIB.get_all_level_actors()
        block, = [a for a in actors if a.get_actor_label() == 'SAR_Occluder']
        center, extent = block.get_actor_bounds(False)
        check(max(abs(extent.x - 10), abs(extent.y - 80), abs(extent.z - 165),
                  abs(center.x - p.x - wall[1]), abs(center.y - p.y - wall[0]),
                  abs(center.z - 265)) < 0.01, 'Wall mismatch')
        models = [a for a in actors if a.get_actor_label() == 'SAR_Mannequin_1']
        check(len(models) == int(target is not None), 'Unexpected model count')
        label = dict(wall=[v / 100 for v in wall], target=None, yaw=None)
        if target:
            actor, = models
            xyz = actor.get_actor_location()
            component = actor.get_component_by_class(ue.SkeletalMeshComponent)
            check(component.get_editor_property('skeletal_mesh') == mesh, 'Mesh mismatch')
            check(max(abs(xyz.x - p.x - target[1]), abs(xyz.y - p.y - target[0]),
                      abs(xyz.z - 100), abs(actor.get_actor_rotation().yaw - yaw)) < 0.01,
                  'Model placement mismatch')
            label.update(target=[(xyz.y - p.y) / 100, (xyz.x - p.x) / 100], yaw=yaw)
        labels[name] = label
    with open(report, 'x') as handle:
        json.dump(labels, handle, indent=2, sort_keys=True)


build()
