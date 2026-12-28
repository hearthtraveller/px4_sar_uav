"""Generate four static group-search fixtures in a dedicated UE 4.27 copy."""
import json
import os

import unreal as ue


ROOT = ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir())
LIB = ue.EditorLevelLibrary
BASE = '/Game/FlyingCPP/Maps/FlyingExampleMap'
# East, north (metres from PlayerStart), yaw (degrees).
LAYOUTS = {
    'Decoys': [],
    'NearPair': [(-.45, 8., 90), (.45, 8., -90)],
    'SplitPair': [(2.25, 8., 90), (3.75, 8., -90)],
    'Group': [(-2.1, 8.6, 150), (0., 7.6, 90), (2.1, 8.6, 30)],
}
# Simple geometric stand-ins share the same material and scale as the scene.
# The nearer post is clipped at the bottom of the front image.
SHAPES = [
    ('Cylinder', -2.55, 5., .72, (.34, .34, 1.44)),
    ('Sphere', -2.55, 5., 1.62, (.38, .38, .38)),
    ('Cube', -2.55, 5., 1.26, (.23, 1.02, .16)),
    ('Cube', 1.65, 3., .74, (.26, .32, 1.48)),
    ('Sphere', 1.65, 3., 1.65, (.34, .34, .34)),
]


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def origin():
    start, = [a for a in LIB.get_all_level_actors() if isinstance(a, ue.PlayerStart)]
    return start.get_actor_location()


def build():
    require(os.path.basename(os.path.normpath(ROOT)).startswith('SAR_Blocks_'), 'Copy only')
    report = os.path.join(ROOT, 'multi_readback.json')
    require(not os.path.exists(report), 'Existing report')
    paths = {name: '/Game/SAR/SAR_' + name for name in LAYOUTS}
    for path in paths.values():
        require(not ue.EditorAssetLibrary.does_asset_exist(path), 'Already exists: ' + path)
    person = ue.load_asset('/Game/Mannequin/Character/Mesh/SK_Mannequin')
    shapes = {s[0]: ue.load_asset('/Engine/BasicShapes/' + s[0]) for s in SHAPES}
    require(person and all(shapes.values()), 'Missing fixture mesh')
    for name, points in LAYOUTS.items():
        require(LIB.new_level_from_template(paths[name], BASE), name)
        p = origin()
        for i, (e, n, yaw) in enumerate(points):
            actor = LIB.spawn_actor_from_object(
                person, ue.Vector(p.x + n*100, p.y + e*100, 100), ue.Rotator(yaw=yaw))
            actor.set_actor_label('TestPerson%d' % i)
        for i, (kind, e, n, z, scale) in enumerate(SHAPES):
            actor = LIB.spawn_actor_from_object(
                shapes[kind], ue.Vector(p.x + n*100, p.y + e*100, 100 + z*100))
            actor.set_actor_scale3d(ue.Vector(*scale))
            actor.set_actor_label('TestShape%d' % i)
        require(LIB.save_current_level(), name)
    results = {}
    for name, points in LAYOUTS.items():
        require(LIB.load_level(paths[name]), name)
        p = origin()
        actors = {a.get_actor_label(): a for a in LIB.get_all_level_actors()}
        people = [a for a in actors.values() if isinstance(a, ue.SkeletalMeshActor)]
        require(len(people) == len(points), 'Unexpected person count')
        coords = []
        for i, (e, n, yaw) in enumerate(points):
            a = actors['TestPerson%d' % i]
            mesh = a.get_component_by_class(ue.SkeletalMeshComponent)
            require(mesh.get_editor_property('skeletal_mesh') == person, 'Wrong model')
            q = a.get_actor_location()
            require(max(abs(q.x-p.x-n*100), abs(q.y-p.y-e*100), abs(q.z-100),
                        abs(a.get_actor_rotation().yaw-yaw)) < .01, 'Person placement')
            coords.append([(q.y-p.y)/100, (q.x-p.x)/100])
        for i, (kind, e, n, z, scale) in enumerate(SHAPES):
            a = actors['TestShape%d' % i]
            mesh = a.get_component_by_class(ue.StaticMeshComponent)
            require(mesh.get_editor_property('static_mesh') == shapes[kind], 'Wrong decoy')
            q = a.get_actor_location()
            s = a.get_actor_scale3d()
            require(max(abs(q.x-p.x-n*100), abs(q.y-p.y-e*100), abs(q.z-100-z*100),
                        abs(s.x-scale[0]), abs(s.y-scale[1]), abs(s.z-scale[2])) < .01,
                    'Decoy placement')
        results[name] = coords
        ue.log('MULTI_CHECK ' + name)
    with open(report, 'x') as f:
        json.dump(results, f, indent=2, sort_keys=True)


build()
