"""UE4.27 commandlet for a matched pair of fixed, initially occluded SAR scenes."""
import json
import os

import unreal as ue

ROOT = ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir())
LIB = ue.EditorLevelLibrary
BASE = '/Game/FlyingCPP/Maps/FlyingExampleMap'
CASES = {'SAR_WallTarget': True, 'SAR_WallEmpty': False}
WALL = 'SAR_Occluder'
TARGET = 'SAR_Mannequin_1'


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def origin():
    start, = [a for a in LIB.get_all_level_actors() if isinstance(a, ue.PlayerStart)]
    return start.get_actor_location()


def build():
    require(os.path.basename(os.path.normpath(ROOT)).startswith('SAR_Blocks_'),
            'Requires a dedicated SAR_Blocks_ copy')
    report = os.path.join(ROOT, 'occlusion_check.json')
    require(not os.path.exists(report), 'Existing experiment')
    for name in CASES:
        require(not ue.EditorAssetLibrary.does_asset_exist('/Game/SAR/' + name),
                'Refusing to overwrite ' + name)
    mesh = ue.load_asset('/Game/Mannequin/Character/Mesh/SK_Mannequin')
    cube = ue.load_asset('/Engine/BasicShapes/Cube')
    require(mesh and cube, 'Missing assets')
    for name, positive in CASES.items():
        require(LIB.new_level_from_template('/Game/SAR/' + name, BASE), name)
        p = origin()
        wall = LIB.spawn_actor_from_object(cube, ue.Vector(p.x + 740, p.y + 130, 265))
        wall.set_actor_scale3d(ue.Vector(0.2, 1.6, 3.3))
        wall.set_actor_label(WALL)
        if positive:
            actor = LIB.spawn_actor_from_object(
                mesh, ue.Vector(p.x + 1000, p.y + 180, 100), ue.Rotator(yaw=90.0))
            actor.set_actor_label(TARGET)
        require(LIB.save_current_level(), 'Cannot save ' + name)
    result = {}
    for name, positive in CASES.items():
        require(LIB.load_level('/Game/SAR/' + name), 'Cannot read ' + name)
        p = origin()
        actors = [a for a in LIB.get_all_level_actors() if a.get_actor_label() in (WALL, TARGET)]
        require(len(actors) == 1 + int(positive), 'Actor count')
        points = {}
        for actor in actors:
            label = actor.get_actor_label()
            loc = actor.get_actor_location()
            points[label] = [(loc.y - p.y) / 100, (loc.x - p.x) / 100, (loc.z - 100) / 100]
            if label == WALL:
                center, extent = actor.get_actor_bounds(False)
                require(max(abs(extent.x - 10), abs(extent.y - 80),
                            abs(extent.z - 165)) < 0.01, 'Wall bounds')
                require(abs(center.z - 265) < 0.01, 'Wall height')
            else:
                component = actor.get_component_by_class(ue.SkeletalMeshComponent)
                require(component.get_editor_property('skeletal_mesh') == mesh, 'Wrong model')
        require(points[WALL] == [1.3, 7.4, 1.65], 'Wall placement')
        require(points.get(TARGET) == ([1.8, 10, 0] if positive else None), 'Target placement')
        result[name] = points
    with open(report, 'x') as handle:
        json.dump(result, handle, indent=2)


build()
