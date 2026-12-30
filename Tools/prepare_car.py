"""Splits the downloaded GT3 glTF into Body + four wheels, ready for Unreal.

    python -I prepare_car.py <folder with scene.gltf> <output folder>

Model: "Mercedes AMG GT3 Evo 2020 | www.vecarz.com" by vecarz, CC BY 4.0 (see README).
Input is glTF space: X forward, Y up, Z right, metres. Unreal's importer swaps Y and Z.
"""
import json
import math
import os
import shutil
import struct
import sys

CG_HEIGHT = 0.42          # physics origin above the ground
ORIGIN_X = 0.032          # model x of the physics centre of gravity
MOUNT = {'F': 0.845, 'R': 0.83}   # half the physics track widths
AXLE_X = {'F': 1.40, 'R': -1.23}
SPINNING = ('Tyre_Inst', 'Rim_Inst', 'Brake_Disc')

src, out = sys.argv[1], sys.argv[2]
g = json.load(open(os.path.join(src, 'scene.gltf'), encoding='utf-8'))
buf = open(os.path.join(src, 'scene.bin'), 'rb').read()

FMT = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
WIDTH = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


def read(index):
    a = g['accessors'][index]
    view = g['bufferViews'][a['bufferView']]
    code, size = FMT[a['componentType']]
    n = WIDTH[a['type']]
    off = view.get('byteOffset', 0) + a.get('byteOffset', 0)
    stride = view.get('byteStride', size * n)
    return [struct.unpack_from('<' + code * n, buf, off + k * stride) for k in range(a['count'])]


def mul(a, b):
    return [sum(a[k * 4 + r] * b[c * 4 + k] for k in range(4)) for c in range(4) for r in range(4)]


def local(node):
    if 'matrix' in node:
        return node['matrix']
    t = node.get('translation', [0, 0, 0])
    s = node.get('scale', [1, 1, 1])
    x, y, z, w = node.get('rotation', [0, 0, 0, 1])
    m = [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w), 0,
         2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w), 0,
         2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y), 0, 0, 0, 0, 1]
    for c in range(3):
        for r in range(3):
            m[c * 4 + r] *= s[c]
    m[12:15] = t
    return m


instances = []


def walk(index, parent):
    node = g['nodes'][index]
    m = mul(parent, local(node))
    if 'mesh' in node:
        instances.append((node['mesh'], m))
    for child in node.get('children', []):
        walk(child, m)


for root in g['scenes'][g.get('scene', 0)]['nodes']:
    walk(root, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])


def direction(m, v):
    r = [m[i] * v[0] + m[4 + i] * v[1] + m[8 + i] * v[2] for i in range(3)]
    length = math.sqrt(sum(c * c for c in r)) or 1.0
    return [c / length for c in r]


def wheel_of(name, centre):
    x, y, z = centre
    for end in ('F', 'R'):
        radial = math.hypot(x - AXLE_X[end], y - 0.35)
        side = 'L' if z < 0 else 'R'
        if any(k in name for k in SPINNING) and abs(z) > 0.55 and radial < 0.40:
            return end + side
        if 'Screws' in name and abs(z) > 0.85 and radial < 0.13:   # wheel nut
            return end + side
    return None


PARTS = ['Body', 'FL', 'FR', 'RL', 'RR']
# part -> material -> {'attrs': {name: [tuples]}, 'indices': [], 'remap': {}}
parts = {p: {} for p in PARTS}
tyre_points = {p: [] for p in PARTS[1:]}

for mesh_index, m in instances:
    det = (m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2])
           + m[8] * (m[1] * m[6] - m[5] * m[2]))
    for prim_index, prim in enumerate(g['meshes'][mesh_index]['primitives']):
        name = g['materials'][prim['material']]['name']
        attrs = {k: read(v) for k, v in prim['attributes'].items()}
        attrs['POSITION'] = [tuple(m[r] * x + m[4 + r] * y + m[8 + r] * z + m[12 + r] for r in range(3))
                             for x, y, z in attrs['POSITION']]
        if 'NORMAL' in attrs:
            attrs['NORMAL'] = [tuple(direction(m, v)) for v in attrs['NORMAL']]
        if 'TANGENT' in attrs:
            attrs['TANGENT'] = [tuple(direction(m, v)) + (v[3] * (1 if det > 0 else -1),) for v in attrs['TANGENT']]
        indices = [i[0] for i in read(prim['indices'])]
        key = (prim['material'], tuple(sorted(attrs)))
        for t in range(0, len(indices), 3):
            tri = indices[t:t + 3]
            if det < 0:
                tri = [tri[0], tri[2], tri[1]]
            centre = [sum(attrs['POSITION'][i][k] for i in tri) / 3 for k in range(3)]
            part = wheel_of(name, centre) or 'Body'
            group = parts[part].setdefault(key, {'attrs': {k: [] for k in attrs}, 'indices': [], 'remap': {}})
            for i in tri:
                lookup = (mesh_index, prim_index, i)
                j = group['remap'].get(lookup)
                if j is None:
                    j = group['remap'][lookup] = len(group['attrs']['POSITION'])
                    for k, values in attrs.items():
                        group['attrs'][k].append(values[i])
                group['indices'].append(j)
            if part != 'Body' and 'Tyre' in name:
                tyre_points[part].extend(attrs['POSITION'][i] for i in tri)

centres, report = {}, {}
for part, pts in tyre_points.items():
    lo = [min(p[k] for p in pts) for k in range(3)]
    hi = [max(p[k] for p in pts) for k in range(3)]
    end, side = part[0], -1 if part[1] == 'L' else 1
    centres[part] = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, side * MOUNT[end])
    report[part] = {'axle_x': round(centres[part][0], 3), 'radius': round((hi[1] - lo[1]) / 2, 3),
                    'track_centre': round((lo[2] + hi[2]) / 2, 3), 'width': round(hi[2] - lo[2], 3)}
centres['Body'] = (ORIGIN_X, CG_HEIGHT, 0.0)

data = bytearray()
views, accessors, meshes, nodes = [], [], [], []


def add(values, code, component, kind, target, bounds=False):
    while len(data) % 4:
        data.append(0)
    offset = len(data)
    for v in values:
        data.extend(struct.pack('<' + code * len(v), *v))
    views.append({'buffer': 0, 'byteOffset': offset, 'byteLength': len(data) - offset, 'target': target})
    a = {'bufferView': len(views) - 1, 'componentType': component, 'count': len(values), 'type': kind}
    if bounds:
        a['min'] = [min(v[k] for v in values) for k in range(len(values[0]))]
        a['max'] = [max(v[k] for v in values) for k in range(len(values[0]))]
    accessors.append(a)
    return len(accessors) - 1


# Attribute component types in the source, so integer colours or UVs survive unchanged.
source_type = {}
for mesh in g['meshes']:
    for prim in mesh['primitives']:
        for k, v in prim['attributes'].items():
            a = g['accessors'][v]
            source_type[(prim['material'], k)] = (a['componentType'], a['type'], a.get('normalized', False))

for part in PARTS:
    cx, cy, cz = centres[part]
    primitives = []
    for (material, _), group in parts[part].items():
        attributes = {}
        for k, values in group['attrs'].items():
            component, kind, normalized = source_type[(material, k)]
            if k == 'POSITION':
                values = [(x - cx, y - cy, z - cz) for x, y, z in values]
            index = add(values, FMT[component][0], component, kind, 34962, bounds=k == 'POSITION')
            if normalized:
                accessors[index]['normalized'] = True
            attributes[k] = index
        indices = add([(i,) for i in group['indices']], 'I', 5125, 'SCALAR', 34963)
        primitives.append({'attributes': attributes, 'indices': indices, 'material': material})
    name = 'SM_AMG_Body' if part == 'Body' else 'SM_AMG_Wheel' + part
    meshes.append({'name': name, 'primitives': primitives})
    nodes.append({'name': name, 'mesh': len(meshes) - 1})
    report[part if part != 'Body' else 'Body'] = report.get(part, {})
    report[part]['tris'] = sum(len(v['indices']) // 3 for v in parts[part].values())

os.makedirs(out, exist_ok=True)
result = {k: g[k] for k in ('asset', 'materials', 'textures', 'images', 'samplers', 'extensionsUsed',
                            'extensionsRequired') if k in g}
result.update({'scene': 0, 'scenes': [{'nodes': list(range(len(nodes)))}], 'nodes': nodes, 'meshes': meshes,
               'accessors': accessors, 'bufferViews': views,
               'buffers': [{'uri': 'car.bin', 'byteLength': len(data)}]})
json.dump(result, open(os.path.join(out, 'car.gltf'), 'w'))
open(os.path.join(out, 'car.bin'), 'wb').write(data)
shutil.copytree(os.path.join(src, 'textures'), os.path.join(out, 'textures'), dirs_exist_ok=True)
print(json.dumps(report, indent=1))
