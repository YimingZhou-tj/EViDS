"""Independent scenario database. Python 3.7+, standard library only for queries.

JSON is the editable authority; SQLite is a rebuilt query snapshot.
No CARLA server or CarSim solver is started by this module.
"""
import argparse
import bisect
import csv
import hashlib
import json
import math
import sqlite3
from pathlib import Path

ROOT = Path(__file__).resolve().parent / 'scenario_library_data'


def load_database(path=None):
    with open(str(path or ROOT / 'scenarios.json'), encoding='utf-8') as stream:
        db = json.load(stream)
    validate(db)
    return db


def validate(db):
    ids = set()
    for p in db['profiles'].values():
        ss, yy = p['station_m'], p['offset_m']
        if len(ss) != len(yy) or len(ss) < 2 or any(b <= a for a, b in zip(ss, ss[1:])):
            raise ValueError('Invalid profile table: ' + p['id'])
        if not all(math.isfinite(v) for v in ss + yy):
            raise ValueError('Non-finite profile value')
    for s in db['scenarios']:
        if s['id'] in ids:
            raise ValueError('Duplicate scenario: ' + s['id'])
        ids.add(s['id'])
        if s['map'] not in db['maps'] or s['profile_id'] not in db['profiles']:
            raise ValueError('Missing reference: ' + s['id'])
        if s['status'] not in ('legacy_unverified', 'offline_screened', 'template_only'):
            raise ValueError('Invalid scenario status')
        if s['status'] == 'template_only' and s.get('trajectory_file'):
            raise ValueError('Template may not have a runnable trajectory')
        if s['status'] != 'template_only' and not s.get('start_pose'):
            raise ValueError('Missing start pose')
    return True


def query(db, map_name=None, family=None, status=None):
    # Do not alias Town10, Town10HD or optimized maps: their geometry can differ.
    if map_name:
        map_name = map_name.replace('\\', '/').split('/')[-1]
    return [s for s in db['scenarios'] if
            (not map_name or s['map'] == map_name) and
            (not family or s['family'] == family) and
            (not status or s['status'] == status)]


def get_scenario(db, scenario_id):
    for s in db['scenarios']:
        if s['id'] == scenario_id:
            return s
    raise KeyError(scenario_id)


def interpolate(station, ss, yy):
    """Linear visualization only; intentionally not a SPLINE_FLAT replacement."""
    if station <= ss[0]:
        return yy[0]
    if station >= ss[-1]:
        return yy[-1]
    j = bisect.bisect_right(ss, station)
    f = (station - ss[j - 1]) / (ss[j] - ss[j - 1])
    return yy[j - 1] + f * (yy[j] - yy[j - 1])


def cache_signature(db, scenario):
    content = {k: scenario.get(k) for k in ('start_pose', 'length_m', 'placement', 'road_anchor', 'map')}
    content['profile'] = db['profiles'][scenario['profile_id']]
    content['map_source'] = db['maps'][scenario['map']]['xodr']
    return hashlib.sha256(json.dumps(content, sort_keys=True).encode('utf-8')).hexdigest()


def preview_xyz(db, scenario, root=ROOT):
    if scenario['status'] == 'template_only':
        raise ValueError('Template only: ' + '; '.join(scenario['requirements']))
    if scenario.get('trajectory_file'):
        path = (Path(root) / scenario['trajectory_file']).resolve()
        if Path(root).resolve() not in path.parents:
            raise ValueError('Trajectory path must stay inside the database folder')
        if (hashlib.sha256(path.read_bytes()).hexdigest() != scenario['trajectory_sha256'] or
                cache_signature(db, scenario) != scenario['cache_signature']):
            raise ValueError('Cached trajectory is stale or modified: rebuild the database first')
        with open(str(path), encoding='utf-8') as f:
            return [[float(r[k]) for k in ('x_m', 'y_m', 'z_m')] for r in csv.DictReader(f)]
    p, pose = db['profiles'][scenario['profile_id']], scenario['start_pose']
    yaw = math.radians(pose['yaw_deg'])
    n = int(round(scenario['length_m'] / 0.5))
    out = []
    for i in range(n + 1):
        st = i * 0.5
        off = interpolate(st, p['station_m'], p['offset_m'])
        out.append([pose['x_m'] + st * math.cos(yaw) - off * math.sin(yaw),
                    pose['y_m'] + st * math.sin(yaw) + off * math.cos(yaw), pose['z_m']])
    return out


def pose_seed(scenario):
    if scenario['status'] == 'template_only':
        raise ValueError('Unresolved template has no pose seed')
    p = scenario['start_pose']
    yaw = math.radians(p['yaw_deg'])
    return [[p['x_m'], p['y_m'], p['z_m']],
            [p['x_m'] + math.cos(yaw), p['y_m'] + math.sin(yaw), p['z_m']]]


def legacy_library(db):
    """Original six dictionaries, with identical names and numeric values."""
    result = {}
    for s in db['scenarios']:
        if s.get('legacy_record'):
            result.setdefault(s['map'], []).append(dict(s['legacy_record']))
    return result


def gui_library(db):
    result = {}
    for s in db['scenarios']:
        if s['status'] == 'template_only':
            continue
        p = s['start_pose']
        result.setdefault(s['map'], []).append(dict(
            id=s['id'], name=s['name'] if s.get('legacy_record') else s['name'] + ' [' + s['status'] + ']',
            x=p['x_m'], y=p['y_m'], z=p['z_m'], yaw=p['yaw_deg'], length=s['length_m']))
    return result


def export_scenario(db, scenario_id, destination):
    s = get_scenario(db, scenario_id)
    xyz = preview_xyz(db, s)  # reject unresolved templates before writing anything
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=False)
    for name, rows in [('preview_carla_world_xyz.csv', xyz), ('pose_seed_carla_xyz.csv', pose_seed(s))]:
        with (destination / name).open('w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['x_m', 'y_m', 'z_m'])
            w.writerows(rows)
    p = db['profiles'][s['profile_id']]
    with (destination / 'profile_source_table.csv').open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['station_m', 'offset_m'])
        w.writerows(zip(p['station_m'], p['offset_m']))
    if p.get('carsim_interpolation'):
        lines = ['LTARG_TABLE ' + p['carsim_interpolation']]
        lines += ['{:.12g}, {:.12g}'.format(a, b) for a, b in zip(p['station_m'], p['offset_m'])]
        lines.append('ENDTABLE')
        (destination / 'carsim_ltarg_table.txt').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    metadata = dict(scenario=s, profile=p,
                    warning='Preview is linear. XYZ uses CARLA world axes; no global CarSim transform is assumed. '
                            'pose_seed is an orientation seed only, never the complete maneuver. '
                            'LTARG table, when present, retains its original sign and SPLINE_FLAT setting.')
    (destination / 'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')


def build_sqlite(db, path):
    # Rebuild a derived snapshot atomically. No user database is opened for modification.
    path = Path(path)
    staging = path.with_suffix('.building.sqlite')
    if staging.exists():
        staging.unlink()
    con = sqlite3.connect(str(staging))
    try:
        con.executescript('''
        PRAGMA foreign_keys=ON;
        CREATE TABLE maps(id TEXT PRIMARY KEY, description TEXT, payload TEXT NOT NULL);
        CREATE TABLE profiles(id TEXT PRIMARY KEY, name TEXT, payload TEXT NOT NULL);
        CREATE TABLE scenarios(id TEXT PRIMARY KEY, map TEXT REFERENCES maps(id),
          profile_id TEXT REFERENCES profiles(id), family TEXT, name TEXT, status TEXT,
          x_m REAL, y_m REAL, z_m REAL, yaw_deg REAL, length_m REAL, payload TEXT NOT NULL);
        CREATE INDEX scenario_filter ON scenarios(map, family, status);
        ''')
        for k, v in db['maps'].items():
            con.execute('INSERT INTO maps VALUES(?,?,?)', (k, v['description_zh'], json.dumps(v, ensure_ascii=False)))
        for k, v in db['profiles'].items():
            con.execute('INSERT INTO profiles VALUES(?,?,?)', (k, v['name'], json.dumps(v, ensure_ascii=False)))
        for s in db['scenarios']:
            p = s.get('start_pose') or {}
            con.execute('INSERT INTO scenarios VALUES(?,?,?,?,?,?,?,?,?,?,?,?)', (
                s['id'], s['map'], s['profile_id'], s['family'], s['name'], s['status'],
                p.get('x_m'), p.get('y_m'), p.get('z_m'), p.get('yaw_deg'), s.get('length_m'),
                json.dumps(s, ensure_ascii=False)))
        con.commit()
        assert con.execute('PRAGMA integrity_check').fetchone()[0] == 'ok'
        assert not con.execute('PRAGMA foreign_key_check').fetchall()
    finally:
        con.close()
    staging.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command')
    listing = sub.add_parser('list')
    listing.add_argument('--map')
    listing.add_argument('--family')
    listing.add_argument('--status')
    show = sub.add_parser('show'); show.add_argument('id')
    export = sub.add_parser('export'); export.add_argument('id'); export.add_argument('--out', required=True)
    sub.add_parser('rebuild-sqlite')
    args = parser.parse_args()
    db = load_database()
    if args.command == 'list':
        for s in query(db, args.map, args.family, args.status):
            print('{} | {} | {} | {}'.format(s['id'], s['map'], s['family'], s['status']))
    elif args.command == 'show':
        print(json.dumps(get_scenario(db, args.id), ensure_ascii=False, indent=2))
    elif args.command == 'export':
        export_scenario(db, args.id, args.out)
        print(Path(args.out).resolve())
    elif args.command == 'rebuild-sqlite':
        build_sqlite(db, ROOT / 'scenarios.sqlite')
    else:
        parser.print_help()


if __name__ == '__main__':
    main()
