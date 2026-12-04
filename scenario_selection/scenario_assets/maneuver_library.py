"""Scene -> maneuver catalog, rigid frame conversion and complete path export.

Python 3.7+. No simulator, traffic or dynamics settings are changed here.
Editing definitions requires rebuilding the offline support catalog.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
from . import scenario_library as legacy

ROOT = Path(__file__).resolve().parent
DATA = ROOT / 'scenario_library_data'
CATALOG = DATA / 'maneuvers.json'
FRAME_NOTE = ('CarSim local: x forward, y left, z up, meters. CARLA world: left-handed Z-up. '
              'Anchor is the origin of the local reference frame, not necessarily the vehicle start. '
              'This is a local-path placement transform, not a replacement for the existing co-simulation global mapping.')


def signature(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, ensure_ascii=True).encode('utf-8')).hexdigest()


def local_to_world(points, anchor):
    c, s = math.cos(math.radians(anchor['yaw_deg'])), math.sin(math.radians(anchor['yaw_deg']))
    return [[anchor['x_m'] + c*x + s*y, anchor['y_m'] + s*x - c*y,
             anchor['z_m'] + z] for x, y, z in points]


def world_to_local(points, anchor):
    c, s = math.cos(math.radians(anchor['yaw_deg'])), math.sin(math.radians(anchor['yaw_deg']))
    return [[c*(x-anchor['x_m']) + s*(y-anchor['y_m']),
             s*(x-anchor['x_m']) - c*(y-anchor['y_m']), z-anchor['z_m']] for x, y, z in points]


def transform_matrix(anchor):
    c, s = math.cos(math.radians(anchor['yaw_deg'])), math.sin(math.radians(anchor['yaw_deg']))
    return [[c, s, 0, anchor['x_m']], [s, -c, 0, anchor['y_m']],
            [0, 0, 1, anchor['z_m']], [0, 0, 0, 1]]


def template_points(definition, database):
    """Ordered local XYZ samples. Never sort a closed path by x or y."""
    kind, p = definition['kind'], definition.get('parameters', {})
    step = p.get('step_m', .25)
    if kind == 'source_ltarg':
        profile = database['profiles'][definition['profile_id']]
        length = p['length_m']
        stations = sorted(set([length*i/math.ceil(length/step) for i in range(int(math.ceil(length/step))+1)] +
                              [v for v in profile['station_m'] if 0 <= v <= length]))
        return [[v, legacy.interpolate(v, profile['station_m'], profile['offset_m']), 0.] for v in stations]
    if kind == 'circle':
        radius = p['radius_m']; n = int(math.ceil(2*math.pi*radius/step))
        rows = [[radius*math.sin(2*math.pi*i/n), radius*(1-math.cos(2*math.pi*i/n)), 0.] for i in range(n+1)]
        rows[-1] = list(rows[0])
        return rows
    raise ValueError('Not a generated template: '+kind)


def load_catalog(database=None, path=None):
    path = Path(path or CATALOG)
    catalog = json.loads(path.read_text(encoding='utf-8'))
    database = database or legacy.load_database()
    if catalog['database_signature'] != signature(database):
        raise ValueError('Scenario database changed. Rebuild the maneuver catalog before use.')
    payload = {k:v for k,v in catalog.items() if k != 'integrity_sha256'}
    if catalog['integrity_sha256'] != signature(payload):
        raise ValueError('Maneuver catalog changed. Rebuild to recheck road support.')
    if not set(catalog['maps']).issubset({'Town01','Town02','Town03','Town04','Town05'}):
        raise ValueError('Unsupported map outside Town01--05')
    ids = [p['id'] for p in catalog['placements']]
    if len(ids) != len(set(ids)):
        raise ValueError('Duplicate maneuver placement')
    return catalog


def choices(catalog, map_name, scene_id):
    town = map_name.replace('\\', '/').split('/')[-1]
    return [p for p in catalog['placements'] if p['map'] == town and p['scene_id'] == scene_id]


def make_bundle(database, catalog, placement):
    definition = catalog['definitions'][placement['maneuver_id']]
    if placement.get('scenario_id'):
        scenario = legacy.get_scenario(database, placement['scenario_id'])
        world = legacy.preview_xyz(database, scenario)
        local = world_to_local(world, placement['anchor'])
    elif placement.get('world_xyz'):
        world = placement['world_xyz']
        local = world_to_local(world, placement['anchor'])
    else:
        local = template_points(definition, database)
        if signature([row[:2] for row in local]) != placement['local_xy_sha256']:
            raise ValueError('Path geometry changed after support screening; rebuild catalog.')
        if len(local) != len(placement['road_z_m']):
            raise ValueError('Path/elevation sample count mismatch')
        local = [[row[0], row[1], z-placement['anchor']['z_m']] for row,z in zip(local,placement['road_z_m'])]
        world = local_to_world(local, placement['anchor'])
    if len(local) < 3 or not all(math.isfinite(v) for r in local+world for v in r):
        raise ValueError('Invalid full path')
    arc = [0.]
    for a,b in zip(local,local[1:]):
        arc.append(arc[-1]+math.hypot(b[0]-a[0],b[1]-a[1]))
    # Seed direction is the reference-frame tangent, preserving the old two-point interface.
    second = next((p for p in world[1:] if math.hypot(p[0]-world[0][0], p[1]-world[0][1]) > 1e-7), None)
    if second is None:
        raise ValueError('Degenerate path')
    yaw = math.radians(placement['anchor']['yaw_deg'])
    seed = [world[0], [world[0][0]+math.cos(yaw),world[0][1]+math.sin(yaw),world[0][2]]]
    if placement.get('scenario_id'):
        seed = legacy.pose_seed(scenario)  # byte-value compatible with existing presets
    return dict(placement=placement, definition=definition, local_xyz=local, world_xyz=world,
                arc_length_m=arc, pose_seed_carla_xyz=seed,
                transform=transform_matrix(placement['anchor']), frame_note=FRAME_NOTE,
                limitations=catalog['limitations'])


def check_map(catalog, carla_map):
    town = carla_map.name.replace('\\','/').split('/')[-1]
    if town not in catalog['maps']:
        raise ValueError('Only Town01--05 are supported')
    # Normalize BOM/newlines only. Do not accept a same-named modified map.
    actual = hashlib.sha256(carla_map.to_opendrive().lstrip('\ufeff').replace('\r\n','\n').encode('utf-8')).hexdigest()
    if actual != catalog['maps'][town]['runtime_opendrive_sha256']:
        raise ValueError('Loaded CARLA map differs from the screened OpenDRIVE map: '+town)


def carsim_xy_text(bundle):
    return '\n'.join('{:.12g},{:.12g}'.format(p[0],p[1]) for p in bundle['local_xyz'])


def export_bundle(bundle, destination, savemat=None):
    """Full reference path plus separate two-point initialization payload."""
    out = Path(destination)
    out.mkdir(parents=True, exist_ok=False)
    files = [('carsim_local_xyz.csv',bundle['local_xyz']),('carla_world_xyz.csv',bundle['world_xyz'])]
    for name,rows in files:
        with (out/name).open('w',encoding='utf-8',newline='') as f:
            w=csv.writer(f); w.writerow(['index','path_arc_length_m','x_m','y_m','z_m'])
            w.writerows([i,arc]+row for i,(arc,row) in enumerate(zip(bundle['arc_length_m'],rows)))
    (out/'carsim_local_xy.txt').write_text(carsim_xy_text(bundle)+'\n',encoding='utf-8')
    with (out/'pose_seed_carla_xyz.csv').open('w',encoding='utf-8',newline='') as f:
        w=csv.writer(f);w.writerow(['x_m','y_m','z_m']);w.writerows(bundle['pose_seed_carla_xyz'])
    profile = bundle['definition'].get('native_profile')
    if profile:
        with (out/'native_ltarg_source.csv').open('w',newline='',encoding='utf-8') as f:
            w=csv.writer(f);w.writerow(['station_m','offset_left_m']);w.writerows(zip(profile['station_m'],profile['offset_m']))
        text = ['LTARG_TABLE '+profile['carsim_interpolation']]
        text += ['{:.17g}, {:.17g}'.format(a,b) for a,b in zip(profile['station_m'],profile['offset_m'])]
        (out/'native_ltarg_table.txt').write_text('\n'.join(text+['ENDTABLE'])+'\n',encoding='utf-8')
    metadata = {k:v for k,v in bundle.items() if k not in ('local_xyz','world_xyz','arc_length_m')}
    metadata['placement'] = {k:v for k,v in bundle['placement'].items() if k not in ('world_xyz','road_z_m')}
    metadata.update(point_count=len(bundle['world_xyz']), length_m=bundle['arc_length_m'][-1],
        mat_contract={'trajectory_data':'complete CARLA world XYZ, NOT two-point seed',
                      'carsim_local_xyz':'complete right-handed local path; independent origin',
                      'pose_seed_carla_xyz':'two-point initialization only'},
        path_interpolation='XY samples; CarSim re-interpolation must be validated after import. Native LTARG retained separately.',
        status='complete' if savemat else 'csv_only')
    if savemat:
        savemat(str(out/'complete_path.mat'),dict(trajectory_data=bundle['world_xyz'],
            carla_world_xyz=bundle['world_xyz'],carsim_local_xyz=bundle['local_xyz'],
            path_arc_length_m=bundle['arc_length_m'],pose_seed_carla_xyz=bundle['pose_seed_carla_xyz'],
            carla_from_carsim_local=bundle['transform'],coordinate_contract=FRAME_NOTE))
        savemat(str(out/'pose_seed_only.mat'), {'trajectory_data':bundle['pose_seed_carla_xyz']})
    (out/'metadata.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf-8')
    return out
