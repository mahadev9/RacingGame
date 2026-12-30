"""Builds the Red Bull Ring level. Run inside the Unreal Editor:
    exec(open(r'<project>/Tools/build_world.py', encoding='utf-8').read())

Sources: centreline (c) OpenStreetMap contributors (ODbL), heights EU-DEM (Copernicus).
Rerunning replaces the generated assets and the level.
"""
import json
import math
import os
import random

import unreal

PROJECT = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
HALF = 6.5          # must match FRingTrack::HalfWidth
KERB = 1.2
MAP_PATH = '/Game/Maps/RedBullRing'
START_INDEX = 33    # sample on the main straight used as the start line

asset_tools = unreal.AssetToolsHelpers.get_asset_tools()
mel = unreal.MaterialEditingLibrary
eal = unreal.EditorAssetLibrary


# ---------------------------------------------------------------- track data
def load_samples():
    with open(os.path.join(PROJECT, 'Tools/data/centerline_raw.json'), encoding='utf-8-sig') as f:
        raw = json.load(f)
    n = len(raw)

    def smooth(key, sigma):
        r = int(sigma * 3) + 1
        w = [math.exp(-0.5 * (k / sigma) ** 2) for k in range(-r, r + 1)]
        return [sum(w[k + r] * raw[(i + k) % n][key] for k in range(-r, r + 1)) / sum(w) for i in range(n)]

    xs, ys, zs = smooth('x', 0.7), smooth('y', 0.7), smooth('z', 2.5)
    low = min(zs)
    pts = [(xs[(i + START_INDEX) % n], ys[(i + START_INDEX) % n], zs[(i + START_INDEX) % n] - low) for i in range(n)]

    arc = [0.0]
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        arc.append(arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = arc[-1]

    samples = []
    for i in range(n):
        p, a, b = pts[i], pts[(i - 2) % n], pts[(i + 2) % n]
        h0 = math.atan2(p[1] - a[1], p[0] - a[0])
        h1 = math.atan2(b[1] - p[1], b[0] - p[0])
        turn = (h1 - h0 + math.pi) % (2 * math.pi) - math.pi      # + is a right turn
        step = (math.hypot(p[0] - a[0], p[1] - a[1]) + math.hypot(b[0] - p[0], b[1] - p[1])) / 2
        radius = step / abs(turn) if abs(turn) > 1e-3 else 1e6
        t0, t1 = pts[(i - 1) % n], pts[(i + 1) % n]
        dx, dy = t1[0] - t0[0], t1[1] - t0[1]
        length = math.hypot(dx, dy)
        right = (-dy / length, dx / length)

        limit = {-1: 19.0, 1: 19.0}
        if radius < 60:
            inside = 1 if turn > 0 else -1
            limit[inside] = min(limit[inside], max(HALF + 2.5, radius * 0.85))
        for j in range(n):
            gap = abs(arc[j] - arc[i])
            if min(gap, total - gap) < 120:
                continue
            q = pts[j]
            d = math.hypot(q[0] - p[0], q[1] - p[1])
            if d < 45:
                side = 1 if (q[0] - p[0]) * right[0] + (q[1] - p[1]) * right[1] > 0 else -1
                limit[side] = min(limit[side], max(HALF + 1.6, d / 2 - 0.5))
        samples.append({'p': p, 'right': right, 'radius': radius, 'l': limit[-1], 'r': limit[1], 's': arc[i]})

    for key in ('l', 'r'):
        low_pass = [min(samples[(i + k) % n][key] for k in (-1, 0, 1)) for i in range(n)]
        for i in range(n):
            samples[i][key] = sum(low_pass[(i + k) % n] for k in (-1, 0, 1)) / 3
    for i in range(n):
        samples[i]['kerb'] = any(samples[(i + k) % n]['radius'] < 160 for k in (-3, -2, -1, 0, 1, 2, 3))

    os.makedirs(os.path.join(PROJECT, 'Content/Data'), exist_ok=True)
    with open(os.path.join(PROJECT, 'Content/Data/RedBullRing.track'), 'w', newline='\n') as f:
        f.write('x,y,z,limit_left,limit_right,kerb\n')
        for s in samples:
            f.write('%.3f,%.3f,%.3f,%.2f,%.2f,%d\n' % (*s['p'], s['l'], s['r'], s['kerb']))
    return samples, total


# ---------------------------------------------------------------- mesh helpers
class Mesh:
    """Triangles in metres, grouped by material."""

    def __init__(self):
        self.groups = {}

    def tri(self, mat, a, b, c, out):
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        cross = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        if sum(cross[i] * out[i] for i in range(3)) > 0:     # Unreal front faces wind the other way
            b, c = c, b
        self.groups.setdefault(mat, []).append((a, b, c))

    def quad(self, mat, a, b, c, d, out=(0, 0, 1)):
        self.tri(mat, a, b, c, out)
        self.tri(mat, a, c, d, out)

    def box(self, mat, center, size, yaw=0.0):
        c, s = math.cos(yaw), math.sin(yaw)

        def p(i, j, k):
            x, y = i * size[0] / 2, j * size[1] / 2
            return (center[0] + x * c - y * s, center[1] + x * s + y * c, center[2] + k * size[2] / 2)

        self.quad(mat, p(-1, -1, 1), p(1, -1, 1), p(1, 1, 1), p(-1, 1, 1), (0, 0, 1))
        self.quad(mat, p(-1, -1, -1), p(1, -1, -1), p(1, 1, -1), p(-1, 1, -1), (0, 0, -1))
        self.quad(mat, p(1, -1, -1), p(1, 1, -1), p(1, 1, 1), p(1, -1, 1), (c, s, 0))
        self.quad(mat, p(-1, -1, -1), p(-1, 1, -1), p(-1, 1, 1), p(-1, -1, 1), (-c, -s, 0))
        self.quad(mat, p(-1, 1, -1), p(1, 1, -1), p(1, 1, 1), p(-1, 1, 1), (-s, c, 0))
        self.quad(mat, p(-1, -1, -1), p(1, -1, -1), p(1, -1, 1), p(-1, -1, 1), (s, -c, 0))

    def save(self, path, materials, nanite=False, smooth=()):
        # Nanite stays off: ray traced shadows hit its simplified proxy and blotched the road.
        folder, name = path.rsplit('/', 1)
        if eal.does_asset_exist(path):
            sm = eal.load_asset(path)
        else:
            sm = asset_tools.create_asset(name, folder, unreal.StaticMesh, None)
        desc = unreal.StaticMesh.create_static_mesh_description(sm)
        names = list(self.groups)
        for mat in names:
            group = desc.create_polygon_group()
            desc.set_polygon_group_material_slot_name(group, mat)
            cache = {}
            for tri in self.groups[mat]:
                instances = []
                for p in tri:
                    key = tuple(round(v, 3) for v in p) if mat in smooth else None
                    vertex = cache.get(key) if key else None
                    if vertex is None:
                        vertex = desc.create_vertex()
                        desc.set_vertex_position(vertex, unreal.Vector(p[0] * 100, p[1] * 100, p[2] * 100))
                        if key:
                            cache[key] = vertex
                    instance = desc.create_vertex_instance(vertex)
                    desc.set_vertex_instance_uv(instance, unreal.Vector2D(p[0] / 4, (p[1] + p[2]) / 4), 0)
                    instances.append(instance)
                desc.create_triangle(group, instances)
        sm.set_editor_property('static_materials', [
            unreal.StaticMaterial(material_interface=materials[m], material_slot_name=m) for m in names])
        sm.build_from_static_mesh_descriptions([desc], False, False)
        settings = sm.get_editor_property('nanite_settings')
        settings.set_editor_property('enabled', nanite)
        sm.set_editor_property('nanite_settings', settings)
        eal.save_loaded_asset(sm, False)
        return sm


# ---------------------------------------------------------------- materials
def material(name, color, color2=None, roughness=0.8, metallic=0.0, scale=1.0):
    path = '/Game/Materials/' + name
    if eal.does_asset_exist(path):
        m = eal.load_asset(path)
        mel.delete_all_material_expressions(m)
    else:
        m = asset_tools.create_asset(name, '/Game/Materials', unreal.Material, unreal.MaterialFactoryNew())

    def node(cls, x, y):
        return mel.create_material_expression(m, cls, x, y)

    def constant3(rgb, x, y):
        e = node(unreal.MaterialExpressionConstant3Vector, x, y)
        e.set_editor_property('constant', unreal.LinearColor(*rgb, 1.0))
        return e

    def scalar(value, x, y, prop):
        e = node(unreal.MaterialExpressionConstant, x, y)
        e.set_editor_property('r', value)
        mel.connect_material_property(e, '', prop)

    base = constant3(color, -500, 0)
    if color2:
        second = constant3(color2, -500, 150)
        world = node(unreal.MaterialExpressionWorldPosition, -900, 300)
        noise = node(unreal.MaterialExpressionNoise, -600, 300)
        noise.set_editor_property('scale', 0.01 / scale)       # features about `scale` metres
        noise.set_editor_property('levels', 4)
        noise.set_editor_property('output_min', 0.0)
        noise.set_editor_property('output_max', 1.0)
        noise.set_editor_property('turbulence', False)
        mel.connect_material_expressions(world, '', noise, 'Position')
        lerp = node(unreal.MaterialExpressionLinearInterpolate, -250, 50)
        mel.connect_material_expressions(base, '', lerp, 'A')
        mel.connect_material_expressions(second, '', lerp, 'B')
        mel.connect_material_expressions(noise, '', lerp, 'Alpha')
        base = lerp
    mel.connect_material_property(base, '', unreal.MaterialProperty.MP_BASE_COLOR)
    scalar(roughness, -300, 450, unreal.MaterialProperty.MP_ROUGHNESS)
    scalar(metallic, -300, 550, unreal.MaterialProperty.MP_METALLIC)
    mel.recompile_material(m)
    eal.save_loaded_asset(m, False)
    return m


def make_materials():
    return {
        'asphalt': material('M_Asphalt', (0.035, 0.035, 0.037), (0.065, 0.064, 0.062), 0.82, scale=0.6),
        'paint_white': material('M_LineWhite', (0.75, 0.75, 0.72), roughness=0.55),
        'kerb_red': material('M_KerbRed', (0.45, 0.02, 0.015), roughness=0.6),
        'kerb_white': material('M_KerbWhite', (0.7, 0.7, 0.68), roughness=0.6),
        'verge': material('M_Verge', (0.035, 0.085, 0.012), (0.10, 0.16, 0.03), 0.95, scale=3),
        'terrain': material('M_Terrain', (0.02, 0.055, 0.01), (0.09, 0.14, 0.03), 0.97, scale=40),
        'armco': material('M_Armco', (0.45, 0.46, 0.48), roughness=0.42, metallic=0.9),
        'concrete': material('M_Concrete', (0.28, 0.27, 0.25), (0.36, 0.35, 0.33), 0.85, scale=2),
        'seats': material('M_Seats', (0.02, 0.05, 0.22), (0.45, 0.04, 0.03), 0.6, scale=1.5),
        'trunk': material('M_Trunk', (0.07, 0.04, 0.02), roughness=0.9),
        'pine': material('M_Pine', (0.008, 0.035, 0.012), (0.025, 0.07, 0.02), 0.9, scale=2),
        'car_paint': material('M_CarSilver', (0.55, 0.57, 0.60), roughness=0.22, metallic=0.95),
        'car_accent': material('M_CarAccent', (0.0, 0.45, 0.40), roughness=0.3, metallic=0.4),
        'glass': material('M_CarGlass', (0.008, 0.01, 0.012), roughness=0.04, metallic=0.6),
        'carbon': material('M_Carbon', (0.012, 0.012, 0.013), roughness=0.35),
        'tyre': material('M_Tyre', (0.009, 0.009, 0.009), roughness=0.75),
        'rim': material('M_Rim', (0.25, 0.25, 0.26), roughness=0.3, metallic=1.0),
        'light_red': material('M_TailLight', (0.6, 0.005, 0.005), roughness=0.2),
        'light_white': material('M_HeadLight', (0.85, 0.85, 0.8), roughness=0.1, metallic=0.5),
    }


# ---------------------------------------------------------------- track meshes
def interpolate(samples, sub=4):
    n = len(samples)
    out = []
    for i in range(n):
        a, b = samples[i], samples[(i + 1) % n]
        for k in range(sub):
            t = k / sub
            rx = a['right'][0] * (1 - t) + b['right'][0] * t
            ry = a['right'][1] * (1 - t) + b['right'][1] * t
            ln = math.hypot(rx, ry)
            out.append({'p': tuple(a['p'][j] * (1 - t) + b['p'][j] * t for j in range(3)),
                        'right': (rx / ln, ry / ln), 'kerb': a['kerb'],
                        'l': a['l'] * (1 - t) + b['l'] * t, 'r': a['r'] * (1 - t) + b['r'] * t})
    return out


def at(s, lat, dz=0.0):
    return (s['p'][0] + s['right'][0] * lat, s['p'][1] + s['right'][1] * lat, s['p'][2] + dz)


def build_track(fine, mats):
    road, edges, verge, barrier = Mesh(), Mesh(), Mesh(), Mesh()
    n = len(fine)

    def strip(mesh, mat, a, b, lat0, lat1, dz):
        mesh.quad(mat, at(a, lat0, dz), at(b, lat0, dz), at(b, lat1, dz), at(a, lat1, dz))

    for i in range(n):
        a, b = fine[i], fine[(i + 1) % n]
        strip(road, 'asphalt', a, b, -HALF, HALF, 0.0)
        for side in (-1, 1):
            strip(edges, 'paint_white', a, b, side * (HALF - 0.25), side * (HALF - 0.05), 0.006)
            if a['kerb']:
                strip(edges, 'kerb_red' if (i // 1) % 2 else 'kerb_white', a, b, side * HALF, side * (HALF + KERB), 0.025)
            else:
                strip(road, 'asphalt', a, b, side * HALF, side * (HALF + KERB), -0.002)
            key = 'l' if side < 0 else 'r'
            outer_a, outer_b = side * max(a[key], HALF + KERB), side * max(b[key], HALF + KERB)
            verge.quad('verge', at(a, side * (HALF + KERB), -0.01), at(b, side * (HALF + KERB), -0.01),
                       at(b, outer_b + side * 1.5, -0.01), at(a, outer_a + side * 1.5, -0.01))
            inward = (-side * a['right'][0], -side * a['right'][1], 0)
            outward = (-inward[0], -inward[1], 0)
            la, lb = side * a[key], side * b[key]
            for z0, z1 in ((0.25, 0.6), (0.7, 1.05)):
                for offset, normal in ((0.0, inward), (side * 0.08, outward)):
                    barrier.quad('armco', at(a, la + offset, z0), at(b, lb + offset, z0),
                                 at(b, lb + offset, z1), at(a, la + offset, z1), normal)
            if i % 2 == 0:
                barrier.box('armco', at(a, la + side * 0.14, 0.45), (0.1, 0.1, 1.3))

    # start line and grid boxes
    heading = (fine[1]['p'][0] - fine[0]['p'][0], fine[1]['p'][1] - fine[0]['p'][1])
    yaw = math.atan2(heading[1], heading[0])
    for k in range(-12, 13):
        for row in range(2):
            edges.box('paint_white' if (k + row) % 2 else 'carbon', at(fine[0], k * 0.5, 0.004 + row * 0.0005)
                      if row == 0 else (at(fine[0], k * 0.5)[0] + math.cos(yaw) * 0.5,
                                        at(fine[0], k * 0.5)[1] + math.sin(yaw) * 0.5, fine[0]['p'][2] + 0.0045),
                      (0.5, 0.5, 0.008), yaw)
    return road, edges, verge, barrier


def terrain_height_function(samples):
    pts = [s['p'] for s in samples]
    cache = {}

    def height(x, y):
        key = (round(x, 1), round(y, 1))
        if key in cache:
            return cache[key]
        best, weight, total, floor = 1e18, 0.0, 0.0, 1e9
        for p in pts:
            d2 = (p[0] - x) ** 2 + (p[1] - y) ** 2
            best = min(best, d2)
            w = 1.0 / (d2 + 400.0) ** 2
            weight += w
            total += w * p[2]
            if d2 < 34.0 ** 2:
                floor = min(floor, p[2])
        d = math.sqrt(best)
        z = total / weight
        if floor < 1e9:
            z = min(z, floor) - 0.9
        else:
            z -= 0.9
        away = max(0.0, d - 130.0)
        hills = 0.5 + 0.25 * math.sin(x / 213.0) * math.cos(y / 171.0) + 0.25 * math.sin((x + y) / 97.0)
        z += min(away, 700.0) * 0.22 * hills
        cache[key] = (z, d)
        cache[key] = (z, d)
        return cache[key]

    return height


def build_terrain(samples, height):
    mesh = Mesh()
    xs = [s['p'][0] for s in samples]
    ys = [s['p'][1] for s in samples]
    step, margin = 10.0, 650.0
    x0, y0 = min(xs) - margin, min(ys) - margin
    nx = int((max(xs) - min(xs) + 2 * margin) / step)
    ny = int((max(ys) - min(ys) + 2 * margin) / step)
    grid = [[(x0 + i * step, y0 + j * step, height(x0 + i * step, y0 + j * step)[0]) for j in range(ny + 1)]
            for i in range(nx + 1)]
    for i in range(nx):
        for j in range(ny):
            mesh.quad('terrain', grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1])
    return mesh, (x0, y0, nx * step, ny * step)


def build_scenery(samples, fine, height, bounds):
    stands, trees = Mesh(), Mesh()
    total = len(fine)

    def grandstand(index, side, length):
        s = fine[index % total]
        ahead = fine[(index + 1) % total]
        yaw = math.atan2(ahead['p'][1] - s['p'][1], ahead['p'][0] - s['p'][0])
        offset = (s['l'] if side < 0 else s['r']) + 6.0
        for row in range(9):
            c = at(s, side * (offset + row * 1.1), 0.6 + row * 0.65)
            stands.box('concrete', (c[0], c[1], c[2] - (row * 0.65 + 1.6) / 2), (length, 1.1, row * 0.65 + 1.6), yaw)
            stands.box('seats', (c[0], c[1], c[2] + 0.25), (length - 1.0, 0.5, 0.5), yaw)
        roof = at(s, side * (offset + 6.0), 9.0)
        stands.box('armco', roof, (length + 2.0, 9.0, 0.25), yaw)
        for k in (-1, 0, 1):
            post = (roof[0] + math.cos(yaw) * k * length / 2.2 - math.sin(yaw) * side * 3.8,
                    roof[1] + math.sin(yaw) * k * length / 2.2 + math.cos(yaw) * side * 3.8, s['p'][2] + 4.5)
            stands.box('armco', post, (0.3, 0.3, 9.0), yaw)

    count = len(samples)
    grandstand(0, -1, 70.0)
    grandstand(36, -1, 60.0)
    for i in range(1, count):                      # outside of the two tightest corners
        r = samples[i]['radius']
        if r < 45 and r <= samples[i - 1]['radius'] and r <= samples[(i + 1) % count]['radius']:
            a, b, c = samples[i - 1]['p'], samples[i]['p'], samples[(i + 1) % count]['p']
            right_turn = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) > 0
            grandstand(i * 4, -1 if right_turn else 1, 36.0)

    # conifers on the hillsides
    random.seed(7)
    x0, y0, w, h = bounds
    placed = 0
    for _ in range(20000):
        if placed >= 2600:
            break
        x, y = x0 + random.random() * w, y0 + random.random() * h
        z, d = height(x, y)
        if d < 110 or math.sin(x / 140.0) + math.cos(y / 115.0) < -0.1:
            continue
        placed += 1
        size = random.uniform(0.7, 1.5)
        trees.box('trunk', (x, y, z + 1.0 * size), (0.45 * size, 0.45 * size, 2.4 * size))
        for tier, (radius, base, tall) in enumerate(((3.0, 1.8, 4.5), (2.2, 4.3, 4.0), (1.4, 6.6, 3.4))):
            top = (x, y, z + (base + tall) * size)
            ring = [(x + math.cos(k * math.pi / 3) * radius * size, y + math.sin(k * math.pi / 3) * radius * size,
                     z + base * size) for k in range(6)]
            for k in range(6):
                a, b = ring[k], ring[(k + 1) % 6]
                trees.tri('pine', a, b, top, ((a[0] + b[0]) / 2 - x, (a[1] + b[1]) / 2 - y, radius * size * 0.5))
    return stands, trees


# ---------------------------------------------------------------- car meshes (placeholder GT3 shape)
def build_car(mats):
    """Metres, origin at the centre of gravity (0.42 m above ground). X forward."""
    cg = 0.42
    body = Mesh()

    def loft(mat_side, mat_top, stations):
        for (x0, w0, lo0, hi0, t0), (x1, w1, lo1, hi1, t1) in zip(stations, stations[1:]):
            def ring(x, w, lo, hi, t):
                z = lambda v: v - cg
                return [(x, -w * 0.92, z(lo)), (x, -w, z(lo + (hi - lo) * 0.45)), (x, -t, z(hi)),
                        (x, t, z(hi)), (x, w, z(lo + (hi - lo) * 0.45)), (x, w * 0.92, z(lo))]
            a, b = ring(x0, w0, lo0, hi0, t0), ring(x1, w1, lo1, hi1, t1)
            normals = [(0, -1, -0.2), (0, -1, 0.4), (0, 0, 1), (0, 1, 0.4), (0, 1, -0.2), (0, 0, -1)]
            for k in range(6):
                j = (k + 1) % 6
                body.quad(mat_top if k == 2 else mat_side, a[k], a[j], b[j], b[k], normals[k])
        for station, nx in ((stations[0], -1), (stations[-1], 1)):
            x, w, lo, hi, t = station
            p = [(x, -w * 0.92, lo - cg), (x, -w, lo + (hi - lo) * 0.45 - cg), (x, -t, hi - cg),
                 (x, t, hi - cg), (x, w, lo + (hi - lo) * 0.45 - cg), (x, w * 0.92, lo - cg)]
            for k in range(1, 5):
                body.tri(mat_side, p[0], p[k], p[k + 1], (nx, 0, 0))

    # x, half width, underside, shoulder height, half width at shoulder
    loft('car_paint', 'car_paint', [
        (-2.28, 0.90, 0.30, 0.92, 0.82), (-1.95, 0.98, 0.14, 0.98, 0.80), (-1.26, 1.00, 0.10, 0.96, 0.74),
        (-0.60, 0.94, 0.09, 0.90, 0.72), (0.45, 0.93, 0.09, 0.88, 0.70), (1.37, 0.99, 0.09, 0.80, 0.66),
        (1.95, 0.96, 0.09, 0.66, 0.66), (2.32, 0.86, 0.12, 0.48, 0.62)])
    loft('glass', 'car_paint', [
        (-1.45, 0.72, 0.90, 0.95, 0.60), (-0.75, 0.74, 0.88, 1.24, 0.52), (0.05, 0.73, 0.86, 1.24, 0.54),
        (0.80, 0.70, 0.84, 0.88, 0.62)])
    body.box('carbon', (2.32, 0, 0.10 - cg), (0.35, 1.96, 0.04))       # splitter
    body.box('carbon', (-2.25, 0, 0.24 - cg), (0.30, 1.70, 0.18))      # diffuser
    body.box('carbon', (2.33, 0, 0.30 - cg), (0.04, 1.10, 0.22))       # grille
    body.box('carbon', (-2.20, 0, 1.24 - cg), (0.38, 1.90, 0.035))     # wing
    body.box('car_accent', (-2.20, 0, 1.262 - cg), (0.10, 1.90, 0.012))
    for side in (-1, 1):
        body.box('carbon', (-2.20, side * 0.955, 1.22 - cg), (0.46, 0.025, 0.24))
        body.box('carbon', (-2.05, side * 0.45, 1.08 - cg), (0.10, 0.04, 0.30))
        body.box('car_accent', (0.05, side * 0.952, 0.30 - cg), (1.50, 0.03, 0.10))
        body.box('light_red', (-2.29, side * 0.62, 0.74 - cg), (0.03, 0.42, 0.07))
        body.box('light_white', (2.29, side * 0.60, 0.50 - cg), (0.08, 0.30, 0.09))
        body.box('carbon', (0.62, side * 1.00, 0.95 - cg), (0.14, 0.18, 0.09))   # mirrors
        body.box('car_paint', (0.62, side * 0.82, 0.93 - cg), (0.06, 0.24, 0.03))
    body.save('/Game/Vehicles/GT3/SM_GT3Body', mats, nanite=False)

    def wheel(name, radius, width):
        m = Mesh()
        seg = 32

        def ring(r, y):
            return [(r * math.cos(2 * math.pi * k / seg), y, r * math.sin(2 * math.pi * k / seg)) for k in range(seg)]

        h = width / 2
        for r0, y0, r1, y1 in ((radius * 0.66, -h, radius, -h), (radius, -h, radius, h), (radius, h, radius * 0.66, h)):
            a, b = ring(r0, y0), ring(r1, y1)
            for k in range(seg):
                j = (k + 1) % seg
                mid = a[k]
                out = (mid[0], 0, mid[2]) if y0 != y1 else (0, y0, 0)
                m.quad('tyre', a[k], a[j], b[j], b[k], out)
        for side in (-1, 1):
            lip, hub = ring(radius * 0.66, side * h * 0.98), ring(radius * 0.60, side * h * 0.80)
            back = ring(radius * 0.60, side * h * 0.45)
            for k in range(seg):
                j = (k + 1) % seg
                m.quad('rim', lip[k], lip[j], hub[j], hub[k], (0, side, 0))
                m.tri('carbon', back[k], back[j], (0, side * h * 0.45, 0), (0, side, 0))
            for spoke in range(10):
                angle = 2 * math.pi * spoke / 10
                c, s = math.cos(angle), math.sin(angle)
                px, pz = -s * radius * 0.04, c * radius * 0.04
                y = side * h * 0.78
                m.quad('rim', (px, y, pz), (c * radius * 0.61 + px, y, s * radius * 0.61 + pz),
                       (c * radius * 0.61 - px, y, s * radius * 0.61 - pz), (-px, y, -pz), (0, side, 0))
        m.save('/Game/Vehicles/GT3/' + name, mats, nanite=False)

    wheel('SM_GT3WheelFront', 0.34, 0.31)
    wheel('SM_GT3WheelRear', 0.355, 0.32)


# ---------------------------------------------------------------- level and light
def build_level(meshes, samples):
    levels = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    if eal.does_asset_exist(MAP_PATH):
        levels.load_level(MAP_PATH)
        actors.destroy_actors(actors.get_all_level_actors())
    else:
        levels.new_level(MAP_PATH)

    def spawn(cls, label, location=(0, 0, 0), rotation=None):
        a = actors.spawn_actor_from_class(cls, unreal.Vector(*location), rotation or unreal.Rotator())
        a.set_actor_label(label)
        return a

    for label, mesh in meshes:
        a = spawn(unreal.StaticMeshActor, label)
        a.static_mesh_component.set_static_mesh(mesh)

    # Spielberg, late June, 15:00 local: sun 56 degrees high in the south-west (bearing 236).
    sun = spawn(unreal.DirectionalLight, 'Sun_3pm', (0, 0, 20000), unreal.Rotator(roll=0, pitch=-56, yaw=-34))
    light = sun.get_component_by_class(unreal.DirectionalLightComponent)
    light.set_mobility(unreal.ComponentMobility.MOVABLE)
    for key, value in (('intensity', 105000.0), ('atmosphere_sun_light', True), ('light_source_angle', 0.53),
                       ('use_temperature', True), ('temperature', 5800.0), ('cast_cloud_shadows', True),
                       ('cast_raytraced_shadow', unreal.CastRayTracedShadow.ENABLED)):
        light.set_editor_property(key, value)

    spawn(unreal.SkyAtmosphere, 'SkyAtmosphere')
    sky = spawn(unreal.SkyLight, 'SkyLight', (0, 0, 15000))
    sky_component = sky.get_component_by_class(unreal.SkyLightComponent)
    sky_component.set_mobility(unreal.ComponentMobility.MOVABLE)
    sky_component.set_editor_property('real_time_capture', True)
    spawn(unreal.VolumetricCloud, 'Clouds')
    fog = spawn(unreal.ExponentialHeightFog, 'HeightFog')
    fog_component = fog.get_component_by_class(unreal.ExponentialHeightFogComponent)
    fog_component.set_editor_property('fog_density', 0.004)
    fog_component.set_editor_property('fog_height_falloff', 0.05)

    volume = spawn(unreal.PostProcessVolume, 'Grade')
    volume.set_editor_property('unbound', True)
    settings = volume.get_editor_property('settings')
    for key, value in (('auto_exposure_min_brightness', 13.0), ('auto_exposure_max_brightness', 14.5),
                       ('motion_blur_amount', 0.25), ('bloom_intensity', 0.4),
                       ('lumen_final_gather_quality', 2.0), ('lumen_reflection_quality', 2.0),
                       ('lumen_scene_view_distance', 40000.0)):
        settings.set_editor_property('override_' + key, True)
        settings.set_editor_property(key, value)
    volume.set_editor_property('settings', settings)

    first, second = samples[-2]['p'], samples[-1]['p']
    yaw = math.degrees(math.atan2(second[1] - first[1], second[0] - first[0]))
    spawn(unreal.PlayerStart, 'GridSlot', (first[0] * 100, first[1] * 100, first[2] * 100 + 200),
          unreal.Rotator(roll=0, pitch=0, yaw=yaw))
    levels.save_current_level()


def main():
    samples, total = load_samples()
    fine = interpolate(samples)
    mats = make_materials()
    road, edges, verge, barrier = build_track(fine, mats)
    height = terrain_height_function(samples)
    terrain, bounds = build_terrain(samples, height)
    stands, trees = build_scenery(samples, fine, height, bounds)

    meshes = []
    for label, mesh, smooth in (('Road', road, ('asphalt',)), ('KerbsAndLines', edges, ()),
                                ('Verge', verge, ('verge',)), ('Barriers', barrier, ()),
                                ('Terrain', terrain, ('terrain',)), ('Grandstands', stands, ()), ('Forest', trees, ())):
        meshes.append((label, mesh.save('/Game/Track/SM_' + label, mats, smooth=smooth)))
    build_car(mats)
    build_level(meshes, samples)
    return {'lap_m': round(total, 1), 'samples': len(samples),
            'climb_m': round(max(s['p'][2] for s in samples), 1),
            'tris': {l: sum(len(g) for g in m.groups.values()) for l, m in
                     (('road', road), ('terrain', terrain), ('forest', trees))}}


result = main()
