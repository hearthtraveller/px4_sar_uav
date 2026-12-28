"""UE 4.27 Python commandlet. Build static test maps in a dedicated Blocks copy."""

import json
import os

import unreal as ue

BASE = '/Game/FlyingCPP/Maps/FlyingExampleMap'
MESH = '/Game/Mannequin/Character/Mesh/SK_Mannequin'
OUTPUT = '/Game/SAR/'
# Test fixture only. No runtime code reads these placements.
CASES = {'SAR_Empty': (), 'SAR_Inside': (0,), 'SAR_Outside': (5,), 'SAR_Mixed': (0, 5)}
LIB = ue.EditorLevelLibrary
ROOT = ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir())


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def origin():
    starts = [a for a in LIB.get_all_level_actors() if isinstance(a, ue.PlayerStart)]
    require(len(starts) == 1, 'Expected one PlayerStart')
    return starts[0].get_actor_location()


def build():
    require(os.path.basename(os.path.normpath(ROOT)).startswith('SAR_Blocks_'),
            'Run only in a SAR_Blocks_ project copy')
    mesh = ue.load_asset(MESH)
    require(mesh is not None, 'Missing template Mannequin')
    for case in CASES:
        require(not ue.EditorAssetLibrary.does_asset_exist(OUTPUT + case),
                'Refusing to replace existing map: ' + case)
    for case, offsets in CASES.items():
        require(LIB.new_level_from_template(OUTPUT + case, BASE), 'Cannot create ' + case)
        p = origin()
        for index, east in enumerate(offsets):
            # Blocks floor top is Z=100 cm. Local +X corresponds to north.
            location = ue.Vector(p.x + 800, p.y + east * 100, 100)
            actor = LIB.spawn_actor_from_object(mesh, location, ue.Rotator(yaw=90.0))
            require(isinstance(actor, ue.SkeletalMeshActor), 'Mannequin spawn failed')
            actor.set_actor_label('SAR_Mannequin_%d' % (index + 1))
        require(LIB.save_current_level(), 'Cannot save ' + case)
    # Read back from disk, including the unchanged template as a negative control.
    report = {}
    for case, offsets in list(CASES.items()) + [('Original', ())]:
        require(LIB.load_level(BASE if case == 'Original' else OUTPUT + case), 'Load ' + case)
        p = origin()
        actors = [a for a in LIB.get_all_level_actors()
                  if a.get_actor_label().startswith('SAR_Mannequin_')]
        points = []
        for actor in actors:
            component = actor.get_component_by_class(ue.SkeletalMeshComponent)
            require(component.get_editor_property('skeletal_mesh') == mesh, 'Wrong mesh')
            loc = actor.get_actor_location()
            points.append([(loc.y - p.y) / 100, (loc.x - p.x) / 100, loc.z])
        require(sorted(points) == [[e, 8, 100] for e in offsets], 'Placement error ' + case)
        report[case] = sorted(points)
        ue.log('LEVEL_CHECK %s count=%d' % (case, len(points)))
    with open(os.path.join(ROOT, 'sar_layout_check.json'), 'x') as handle:
        json.dump({'axes': ['east_m_from_start', 'north_m_from_start', 'ue_z_cm'],
                   'levels': report}, handle, indent=2)


build()
