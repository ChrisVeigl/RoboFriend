#!/usr/bin/env python3
"""
Test of the guide walls in nav_model.py, as the navigation editor uses them: keeping the choices
when the floor plan changes (GuideSet.merge), guides.json, the check whether the map is older than
floorplan.svg, and the export of guide walls that are not saved yet.

    python3 nav_model_test.py

Needs the map (map/) and nav_project.json; writes only to a temporary folder.
"""
import copy
import json
import math
import os
import shutil
import sys
import tempfile
import time

import guide_replay as gr
import nav_model as nm

HERE = os.path.dirname(os.path.abspath(__file__))
failed = 0


def check(ok, what):
    global failed
    print(('PASS  ' if ok else 'FAIL  ') + what)
    if not ok:
        failed += 1


def guide(x1, y1, x2, y2, nx, ny, kind='wall', use=True):
    return dict(id=0, use=use, kind=kind, x1=x1, y1=y1, x2=x2, y2=y2, nx=nx, ny=ny, blocked=0.0)


def test_same_face():
    a = guide(0, 0, 2, 0, 0, 1)
    check(nm.same_face(a, guide(0.1, 0.03, 2.2, 0.03, 0, 1)), 'a face moved by 3 cm is the same face')
    check(not nm.same_face(a, guide(0, 0.2, 2, 0.2, 0, 1)), 'a face 20 cm away is another face')
    check(not nm.same_face(a, guide(0, 0, 2, 0, 0, -1)), 'the back side of a wall is another face')
    check(not nm.same_face(a, guide(1.8, 0, 4, 0, 0, 1)), 'a face that only touches the end is another face')
    check(nm.same_face(a, guide(0.5, 0, 1.5, 0, 0, 1)), 'a piece of the face is the same face')


def test_merge():
    suggested = gr.suggest()
    gs = nm.GuideSet()
    info = gs.merge(suggested, 'plan-1')
    check(info['new'] == len(suggested) and not info['kept'] and gs.plan == 'plan-1', 'first suggestion: all new')
    on = [g['id'] for g in gs.items if g['use']]
    off = [g['id'] for g in gs.items if not g['use']]
    gs.get(on[0])['use'] = False                       # the user's choices
    gs.get(off[0])['use'] = True
    drawn = gs.add(1.0, 1.0, 2.0, 1.0, 0, 3)
    check(drawn['kind'] == 'custom' and drawn['ny'] == 1.0 and drawn['use'], 'a drawn guide wall is on, normal of length 1')
    choice = {(g['x1'], g['y1'], g['nx'], g['ny']): g['use'] for g in gs.items if g['kind'] != 'custom'}

    again = gs.merge(suggested, 'plan-1')
    same = all(choice[(g['x1'], g['y1'], g['nx'], g['ny'])] == g['use'] for g in gs.items if g['kind'] != 'custom')
    check(again['kept'] == len(suggested) and not again['new'] and not again['gone'] and same,
          'the same plan again: every choice kept')
    check(sum(g['kind'] == 'custom' for g in gs.items) == 1, 'the drawn guide wall is kept')
    check([g['id'] for g in gs.items] == list(range(len(gs.items))), 'the ids are numbered again')

    # The plan changes: one face moved by 2 cm (the one switched off by hand), one gone, one new.
    changed = copy.deepcopy(suggested)
    moved = next(s for s in changed if s['use'] and not choice[(s['x1'], s['y1'], s['nx'], s['ny'])])
    for k in ('1', '2'):                                # the face switched off by hand moves by 2 cm
        moved['x' + k] += 0.02 * moved['nx']
        moved['y' + k] += 0.02 * moved['ny']
    victim = next(s for s in changed if s is not moved)
    changed.remove(victim)
    changed.append(dict(id=999, use=True, kind='wall', x1=30.0, y1=30.0, x2=32.0, y2=30.0, nx=0.0, ny=-1.0, blocked=0.0))
    info = gs.merge(changed, 'plan-2')
    check(info['new'] == 1 and info['gone'] == 1 and info['kept'] == len(changed) - 1,
          f'changed plan: 1 new, 1 gone, the rest kept ({info["kept"]}/{info["new"]}/{info["gone"]})')
    m = next(g for g in gs.items if g['kind'] != 'custom' and abs(g['x1'] - moved['x1']) < 1e-9
             and abs(g['y1'] - moved['y1']) < 1e-9)
    check(not m['use'], 'a face moved by 2 cm keeps "switched off by hand"')
    new = gs.items[info['new_ids'][0]]
    check(new['x1'] == 30.0 and new['use'], 'the new face comes as suggested (on) and is named in new_ids')
    check(gs.plan == 'plan-2', 'the set names the new plan')
    return gs


def test_move_end():
    gs = nm.GuideSet()
    plan = [guide(0, 0, 2, 0, 0, 1), guide(5, 0, 5, 3, -1, 0)]
    gs.merge(plan, 'plan-1')
    check(gs.move_end(0, 2, 1.5, 0.0) and gs.get(0)['x2'] == 1.5 and (gs.get(0)['nx'], gs.get(0)['ny']) == (0, 1),
          'an end moved along the wall: shorter, same normal')
    check(gs.move_end(0, 2, 1.5, 0.2), 'an end moved off the line')
    g = gs.get(0)
    dot = (g['x2'] - g['x1']) * g['nx'] + (g['y2'] - g['y1']) * g['ny']
    check(abs(dot) < 1e-3 and g['ny'] > 0.9 and abs(math.hypot(g['nx'], g['ny']) - 1) < 1e-3,
          'the normal follows: at right angles, length 1, same side')
    check(gs.move_end(1, 1, 5.0, 1.0) and gs.get(1)['nx'] == -1, 'end 1 moved: same side too')
    before = copy.deepcopy(gs.items)
    check(not gs.move_end(0, 2, 0.1, 0.0, 0.4) and gs.items == before, 'too short: refused, nothing changed')
    check(g['kind'] == 'custom' and g['from']['x2'] == 2, 'the moved one counts as drawn and remembers its face')
    gs.get(1)['use'] = False
    info = gs.merge(plan + [guide(9, 0, 9, 1, 1, 0)], 'plan-2')
    check(info['new'] == 1 and len(gs.items) == 3 and sum(g['x2'] == 1.5 for g in gs.items) == 1
          and [g['use'] for g in gs.items if g.get('from') and g['x1'] == 5] == [False],
          'a new suggestion keeps the moved ones and does not bring their old faces back')


def test_file(gs, tmp):
    fn = os.path.join(tmp, 'guides.json')
    gs.save(fn)
    back = nm.GuideSet.load(fn)
    check(back.items == gs.items and back.plan == gs.plan, 'guides.json: saved and loaded again unchanged')
    with open(fn, encoding='utf-8') as f:
        text = f.read()
    gs.move_end(0, 1, gs.get(0)['x1'] + 0.01, gs.get(0)['y1'])
    gs.save(fn)
    check(nm.GuideSet.load(fn).items == gs.items, 'guides.json: a moved guide wall is saved with its old face')
    check(text.count('\n  {') == len(gs.items), 'guides.json: one guide wall per line')
    check(len(nm.load_guides(fn)) == len(gs.used()), 'load_guides reads the switched-on ones of the same file')
    check(len(nm.GuideSet.load(os.path.join(tmp, 'none.json')).items) == 0, 'no file: an empty set')
    with open(fn, 'w', encoding='utf-8') as f:
        f.write('{"guides": [{"x1": 1}]}')
    try:
        nm.GuideSet.load(fn)
        check(False, 'a broken guides.json is reported')
    except ValueError as ex:
        check('guides.json' in str(ex), 'a broken guides.json is reported')


def test_stale(tmp):
    mp = os.path.join(tmp, 'map')
    os.makedirs(mp)
    svg = os.path.join(tmp, 'plan.svg')
    with open(svg, 'w') as f:
        f.write('<svg/>')
    check(nm.map_is_stale(mp, svg), 'no map yet: it must be made')
    with open(os.path.join(mp, 'map.json'), 'w') as f:
        json.dump(dict(source_crc=nm.file_crc(svg)), f)
    check(not nm.map_is_stale(mp, svg), 'map made from this floorplan.svg: up to date')
    with open(svg, 'w') as f:
        f.write('<svg><path/></svg>')
    check(nm.map_is_stale(mp, svg), 'floorplan.svg changed: the map is out of date')
    with open(os.path.join(mp, 'map.json'), 'w') as f:
        json.dump({}, f)                                 # a map made before source_crc: the file times count
    later = time.time() + 10
    os.utime(svg, (later, later))
    check(nm.map_is_stale(mp, svg), 'old map.json without source_crc: a newer floorplan.svg makes it out of date')
    a = nm.plan_stamp(mp, svg)
    with open(svg, 'a') as f:
        f.write(' ')
    check(a != nm.plan_stamp(mp, svg), 'the plan stamp changes with floorplan.svg')


def test_doors(tmp):
    found = gr.suggest_doors()
    check(len(found) >= 10 and all(0.6 < math.hypot(d['x2'] - d['x1'], d['y2'] - d['y1']) < 1.5 for d in found),
          f'{len(found)} doors are found in the plan')
    lab = [d for d in found if nm.same_door(d, dict(x1=6.72, y1=11.35, x2=5.77, y2=11.35, nx=0, ny=1))]
    check(len(lab) == 1 and lab[0]['stop'] == 1.2, 'the door between the open office and the lounge swings to the office, stop 120 cm')
    gs = nm.GuideSet(os.path.join(tmp, 'doors.json'))
    info = gs.merge_doors(found)
    check(info['new'] == len(found) and not info['gone'], 'all doors are new at first')
    d = gs.door(lab[0]['id'])
    d.update(stop=1.5, opener='lab_door', name='IoT lab'); gs.door(0)['use'] = False
    snap = gs.snapshot()
    moved = [dict(x, x1=x['x1'] + 0.05, x2=x['x2'] + 0.05) for x in found[:-1]][::-1]
    info = gs.merge_doors(moved)
    d = next(x for x in gs.doors if x['opener'])
    check(info == dict(kept=len(found) - 1, new=0, gone=1, new_ids=[]) and d['stop'] == 1.5 and d['name'] == 'IoT lab' and
          sum(not x['use'] for x in gs.doors) == 1, 'plan changed: on/off, stop distance, opener and name are kept')
    gs.restore(snap)
    gs.save()
    back = nm.GuideSet.load(gs.path)
    check(back.doors == gs.doors and back.items == [], 'guides.json: the doors are saved and loaded again')
    faces = nm.door_faces(gs.doors)
    check(len(faces) == 2 * (len(found) - 1) and all(f['door'] for f in faces), 'two faces per switched-on door')
    check(len(gr.load_guides(gs.path)) == len(faces), 'guide_replay.py takes the doors as guides')

    proj = nm.Project.load(os.path.join(HERE, 'nav_project.json'))
    proj.guide_set = gs
    files = proj.export_robot(nm.NavMap(), os.path.join(tmp, 'nav-doors'), with_grid=False)
    with open(files[0], encoding='utf-8') as f:
        text = f.read()
    lines = [l for l in text.split('\n') if l.startswith('DOOR ')]
    check('\nNAV 3\n' in text and len(lines) == len(found) - 1 and sum(l.endswith(' 1500 lab_door|IoT lab|Open office|Lounge / kitchen') for l in lines) == 1,
          f'export: version 3 with {len(lines)} DOOR lines, stop distance, opener, name and rooms')
    with open(os.path.join(tmp, 'nav-doors', 'nav.txt'), encoding='utf-8') as f:
        sys.path.insert(0, os.path.join(HERE, '..', '..', 'AIHub'))
        from robofriend.robot_map import parse_nav
        nav = parse_nav(f.read())
    check(len(nav['doors']) == len(lines) and any(x['opener'] == 'lab_door' and x['name'] == 'IoT lab' and
                                                  x['rooms'] == ('Open office', 'Lounge / kitchen') for x in nav['doors']),
          'the hub reads the doors')
    for x in gs.doors:
        x['use'] = False
    files = proj.export_robot(nm.NavMap(), os.path.join(tmp, 'nav-doors'), with_grid=False)
    with open(files[0], encoding='utf-8') as f:
        check('\nNAV 2\n' in f.read(), 'export without doors: version 2, for firmware v0.7')


def test_export(gs, tmp):
    nav_map = nm.NavMap()
    proj = nm.Project.load(os.path.join(HERE, 'nav_project.json'))
    proj.guides_file = os.path.join(tmp, 'missing.json')
    proj.guide_set = gs                                 # what the editor holds, not saved anywhere
    files = proj.export_robot(nav_map, os.path.join(tmp, 'nav'), with_grid=False)
    with open(files[0], encoding='utf-8') as f:
        lines = [l for l in f if l.startswith('GUIDE ')]
    check(len(lines) == len(gs.used()), f'export: the switched-on guide walls of the editor ({len(lines)} GUIDE lines)')
    x1, y1, x2, y2, nx, ny = (float(v) for v in lines[0].split()[1:])
    check(abs(math.hypot(nx, ny) - 1) < 1e-3 and abs((x2 - x1) * nx + (y2 - y1) * ny) < 2,
          'export: the normal is a unit vector at right angles to the face')
    for g in gs.items:
        g['use'] = True
    msgs = [m for lvl, m in proj.check(nav_map) if lvl == 'error']
    check(len(gs.items) <= nm.MAX_GUIDES or any('guide walls switched on' in m for m in msgs),
          f'check: more than {nm.MAX_GUIDES} guide walls switched on is an error')


def main():
    tmp = tempfile.mkdtemp(prefix='nav_model_test_')
    try:
        test_same_face()
        test_move_end()
        gs = test_merge()
        test_file(copy.deepcopy(gs), tmp)
        test_stale(tmp)
        test_doors(tmp)
        test_export(gs, tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('all tests passed' if not failed else f'{failed} test(s) FAILED')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
