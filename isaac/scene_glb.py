"""USD 창고 장면을 관제 화면용 glTF 바이너리(GLB)로 내보낸다.

관제 화면(dashboard/index.html, three.js)이 Isaac 월드와 같은 메시·재질로 창고를 그리게 한다.
- 메시(에셋 인스턴스 안까지), 상자(Cube), 원기둥(Cylinder)을 월드 좌표로 바꿔 재질별로 한 덩어리씩 합친다.
- 재질: UsdPreviewSurface는 diffuseColor·roughness·metallic·opacity·emissiveColor를, 로컬 텍스처(바닥·간판)는
  이미지째 넣는다. 에셋의 MDL(OmniPBR) 재질은 상수 색이 있으면 그 색, 텍스처뿐이면 fallback(에셋별 대표 색)을 쓴다.
- 좌표: glTF는 Y 위라 ROS/USD (x, y, z) → (x, z, −y)로 바꿔 넣는다.
관제 화면은 위에서 내려다보므로 지붕·천장 조명 등은 skip으로 빼고, z_max 위로 완전히 올라간 것도 뺀다.
"""
import json
import os
import struct

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdShade


def _flat_normals(p):
    n = np.cross(p[1::3] - p[0::3], p[2::3] - p[0::3])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.where(ln > 1e-12, n / np.maximum(ln, 1e-12), np.array([0, 0, 1.0]))
    return np.repeat(n, 3, axis=0)


def _cube_tris(size):
    h = size / 2
    P, N, U = [], [], []
    for ax in range(3):
        for s in (-1, 1):
            u, v = [(1, 2), (2, 0), (0, 1)][ax]
            c = [np.zeros(3) for _ in range(4)]
            for i, (a, b) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
                c[i][ax], c[i][u], c[i][v] = s * h, a * h, b * h
            order = (0, 1, 2, 0, 2, 3) if s > 0 else (0, 2, 1, 0, 3, 2)
            for k in order:
                P.append(c[k]); N.append([s if j == ax else 0 for j in range(3)])
                U.append(((c[k][u] / size) + .5, (c[k][v] / size) + .5))
    return np.array(P), np.array(N, float), np.array(U)


def _cyl_tris(r, h, axis, seg=20):
    P, N = [], []
    a = np.linspace(0, 2 * np.pi, seg + 1)
    for i in range(seg):
        c0, s0, c1, s1 = np.cos(a[i]), np.sin(a[i]), np.cos(a[i + 1]), np.sin(a[i + 1])
        q = [(r * c0, r * s0, -h / 2), (r * c1, r * s1, -h / 2), (r * c1, r * s1, h / 2), (r * c0, r * s0, h / 2)]
        n = [(c0, s0, 0), (c1, s1, 0), (c1, s1, 0), (c0, s0, 0)]
        for k in (0, 1, 2, 0, 2, 3):
            P.append(q[k]); N.append(n[k])
        for z, sg in ((h / 2, 1), (-h / 2, -1)):
            tri = [(0, 0, z), (r * c0, r * s0, z), (r * c1, r * s1, z)] if sg > 0 else \
                  [(0, 0, z), (r * c1, r * s1, z), (r * c0, r * s0, z)]
            P += tri; N += [(0, 0, sg)] * 3
    P, N = np.array(P, float), np.array(N, float)
    perm = {'X': [2, 0, 1], 'Y': [1, 2, 0], 'Z': [0, 1, 2]}[axis]     # Z 기준으로 만든 뒤 축을 돌린다
    inv = np.argsort(perm)
    return P[:, inv], N[:, inv], np.zeros((len(P), 2))


def _mesh_tris(mesh):
    pts = np.array(mesh.GetPointsAttr().Get() or [], float)
    cnt = np.array(mesh.GetFaceVertexCountsAttr().Get() or [], int)
    idx = np.array(mesh.GetFaceVertexIndicesAttr().Get() or [], int)
    if len(pts) == 0 or len(cnt) == 0:
        return None
    keep = cnt >= 3
    starts = np.concatenate([[0], np.cumsum(cnt)[:-1]])
    ntri = np.where(keep, cnt - 2, 0)
    f = np.repeat(np.arange(len(cnt)), ntri)
    k = np.arange(ntri.sum()) - np.repeat(np.cumsum(ntri) - ntri, ntri) + 1
    corners = np.stack([starts[f], starts[f] + k, starts[f] + k + 1], 1).reshape(-1)   # 면 꼭짓점(face-varying) 번호
    if mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded:
        corners = corners.reshape(-1, 3)[:, [0, 2, 1]].reshape(-1)
    P = pts[idx[corners]]

    def gather(vals, interp, indices=None):
        vals = np.asarray(vals, float)
        if indices is not None and len(indices):
            vals = vals[np.asarray(indices, int)]
        if interp == UsdGeom.Tokens.faceVarying and len(vals) == len(idx):
            return vals[corners]
        if interp in (UsdGeom.Tokens.vertex, UsdGeom.Tokens.varying) and len(vals) == len(pts):
            return vals[idx[corners]]
        if interp == UsdGeom.Tokens.uniform and len(vals) == len(cnt):
            return vals[f.repeat(3)]
        return None

    N = None
    pv = UsdGeom.PrimvarsAPI(mesh)
    nv = pv.GetPrimvar('normals')
    if nv and nv.HasValue():
        N = gather(nv.Get(), nv.GetInterpolation(), nv.GetIndices() if nv.IsIndexed() else None)
    elif mesh.GetNormalsAttr().HasValue():
        N = gather(mesh.GetNormalsAttr().Get(), mesh.GetNormalsInterpolation())
    if N is None:
        N = _flat_normals(P)
    U = None
    st = pv.GetPrimvar('st')
    if st and st.HasValue():
        U = gather(st.Get(), st.GetInterpolation(), st.GetIndices() if st.IsIndexed() else None)
    if U is None:
        U = np.zeros((len(P), 2))
    return P, N, U


class SceneGLB:
    def __init__(self, stage, skip=(), z_max=None, fallback_rgb=None, tex_root=''):
        self.stage, self.skip, self.z_max = stage, tuple(skip), z_max
        self.fallback_rgb = fallback_rgb or (lambda prim: None)
        self.tex_root = tex_root
        self.groups = {}            # 재질 키 → {'mat': dict, 'P': [], 'N': [], 'U': []}
        self.local_cache = {}
        self.xf = UsdGeom.XformCache(Usd.TimeCode.Default())
        self.bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        self.n_prims = 0

    # ── 재질 ──────────────────────────────────────────────────────────
    def _material(self, prim):
        m, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        if not m:
            rgb = self.fallback_rgb(prim)
            return (('fb',) + tuple(np.round(rgb, 2)) if rgb else ('none',)), \
                {'rgb': rgb or (0.6, 0.62, 0.64), 'rough': .7, 'metal': 0.0}
        key = m.GetPath().pathString
        sh = UsdShade.Shader.Get(self.stage, m.GetPath().AppendChild('S'))
        d = {'rgb': None, 'rough': .6, 'metal': 0.0, 'opacity': 1.0, 'emit': None, 'tex': None}
        if not sh:
            src = m.ComputeSurfaceSource('mdl')[0] or m.ComputeSurfaceSource()[0]
            sh = src if src else None
        if sh:
            sid = sh.GetIdAttr().Get() if sh.GetIdAttr() else None
            if sid == 'UsdPreviewSurface':
                di = sh.GetInput('diffuseColor')
                if di and di.HasConnectedSource():
                    t = di.GetConnectedSource()[0]
                    f = UsdShade.Shader(t.GetPrim()).GetInput('file')
                    path = f.Get().path if f and f.Get() else ''
                    full = path if os.path.isabs(path) else os.path.join(self.tex_root, path)
                    if os.path.isfile(full):
                        d['tex'] = full
                    d['rgb'] = (1, 1, 1)
                elif di and di.Get() is not None:
                    d['rgb'] = tuple(di.Get())
                for nm, k in (('roughness', 'rough'), ('metallic', 'metal'), ('opacity', 'opacity')):
                    i = sh.GetInput(nm)
                    if i and i.Get() is not None:
                        d[k] = float(i.Get())
                e = sh.GetInput('emissiveColor')
                if e and e.Get() is not None and max(e.Get()) > 0:
                    d['emit'] = tuple(e.Get())
            else:                                                   # MDL(OmniPBR 등): 상수 입력만 읽는다
                for nm in ('diffuse_color_constant', 'diffuse_tint'):
                    i = sh.GetInput(nm)
                    if i and i.Get() is not None and d['rgb'] is None and nm == 'diffuse_color_constant':
                        d['rgb'] = tuple(i.Get())
                has_tex = any(sh.GetInput(nm) and sh.GetInput(nm).Get() for nm in ('diffuse_texture', 'albedo_texture'))
                if has_tex or d['rgb'] is None:
                    d['rgb'] = self.fallback_rgb(prim) or d['rgb'] or (0.6, 0.62, 0.64)
                for nm, k in (('reflection_roughness_constant', 'rough'), ('metallic_constant', 'metal')):
                    i = sh.GetInput(nm)
                    if i and i.Get() is not None:
                        d[k] = float(i.Get())
                key = ('mdl', tuple(np.round(d['rgb'], 2)), round(d['rough'], 1), round(d['metal'], 1))
        if d['rgb'] is None:
            d['rgb'] = self.fallback_rgb(prim) or (0.6, 0.62, 0.64)
        return key, d

    # ── 형상 ──────────────────────────────────────────────────────────
    def _local(self, prim):
        src = prim.GetPrimInPrototype() if prim.IsInstanceProxy() else prim
        ck = src.GetPath().pathString
        if prim.IsInstanceProxy() and ck in self.local_cache:
            return self.local_cache[ck]
        if prim.IsA(UsdGeom.Mesh):
            r = _mesh_tris(UsdGeom.Mesh(prim))
        elif prim.IsA(UsdGeom.Cube):
            r = _cube_tris(UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0)
        elif prim.IsA(UsdGeom.Cylinder):
            c = UsdGeom.Cylinder(prim)
            r = _cyl_tris(c.GetRadiusAttr().Get() or 1.0, c.GetHeightAttr().Get() or 2.0, c.GetAxisAttr().Get() or 'Z')
        else:
            r = None
        if prim.IsInstanceProxy():
            self.local_cache[ck] = r
        return r

    def add_stage(self, root='/World'):
        it = iter(Usd.PrimRange(self.stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)))
        for p in it:
            if p.GetPath().pathString.startswith(self.skip):
                it.PruneChildren()
                continue
            im = UsdGeom.Imageable(p)
            if im and im.ComputeVisibility() == UsdGeom.Tokens.invisible:
                it.PruneChildren()
                continue
            if not (p.IsA(UsdGeom.Mesh) or p.IsA(UsdGeom.Cube) or p.IsA(UsdGeom.Cylinder)):
                continue
            if im.ComputePurpose() in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy):
                continue
            if self.z_max is not None and self.bc.ComputeWorldBound(p).ComputeAlignedRange().GetMin()[2] >= self.z_max:
                continue
            loc = self._local(p)
            if loc is None or len(loc[0]) == 0:
                continue
            P, N, U = loc
            M = np.array(self.xf.GetLocalToWorldTransform(p), float)      # 행 벡터 규약: v' = v·M
            Pw = P @ M[:3, :3] + M[3, :3]
            if self.z_max is not None:                          # 벽·기둥처럼 위로 뻗은 것은 z_max에서 눌러 담는다
                Pw[:, 2] = np.minimum(Pw[:, 2], self.z_max)
            Nw = N @ np.linalg.inv(M[:3, :3]).T
            Nw /= np.maximum(np.linalg.norm(Nw, axis=1, keepdims=True), 1e-12)
            if np.linalg.det(M[:3, :3]) < 0:                               # 거울 변환이면 감는 방향을 되돌린다
                Pw = Pw.reshape(-1, 3, 3)[:, [0, 2, 1]].reshape(-1, 3)
                Nw = Nw.reshape(-1, 3, 3)[:, [0, 2, 1]].reshape(-1, 3)
                U = U.reshape(-1, 3, 2)[:, [0, 2, 1]].reshape(-1, 2)
            key, md = self._material(p)
            g = self.groups.setdefault(key, {'mat': md, 'P': [], 'N': [], 'U': []})
            g['P'].append(Pw); g['N'].append(Nw); g['U'].append(U)
            self.n_prims += 1

    # ── GLB 쓰기 ──────────────────────────────────────────────────────
    def write(self, path):
        js = {'asset': {'version': '2.0', 'generator': 'TandemStow isaac/scene_glb.py'}, 'scene': 0,
              'scenes': [{'nodes': []}], 'nodes': [], 'meshes': [], 'materials': [], 'accessors': [],
              'bufferViews': [], 'buffers': []}
        blob = bytearray()

        def view(data, target=None):
            while len(blob) % 4:
                blob.append(0)
            off = len(blob)
            blob.extend(data)
            v = {'buffer': 0, 'byteOffset': off, 'byteLength': len(data)}
            if target:
                v['target'] = target
            js['bufferViews'].append(v)
            return len(js['bufferViews']) - 1

        def acc(arr, typ, minmax=False):
            arr = np.ascontiguousarray(arr, np.float32)
            a = {'bufferView': view(arr.tobytes(), 34962), 'componentType': 5126, 'count': len(arr), 'type': typ}
            if minmax:
                a['min'], a['max'] = arr.min(0).tolist(), arr.max(0).tolist()
            js['accessors'].append(a)
            return len(js['accessors']) - 1

        images = {}
        ntri = 0
        for key, g in self.groups.items():
            P = np.concatenate(g['P']); N = np.concatenate(g['N']); U = np.concatenate(g['U'])
            ntri += len(P) // 3
            Py = np.stack([P[:, 0], P[:, 2], -P[:, 1]], 1)                # ROS(z 위) → glTF(y 위)
            Ny = np.stack([N[:, 0], N[:, 2], -N[:, 1]], 1)
            md = g['mat']
            mat = {'pbrMetallicRoughness': {'baseColorFactor': [*map(float, md['rgb'][:3]), float(md.get('opacity', 1))],
                                            'metallicFactor': float(md['metal']), 'roughnessFactor': float(md['rough'])},
                   'doubleSided': True, 'name': str(key)[-60:]}
            if md.get('opacity', 1) < 1:
                mat['alphaMode'] = 'BLEND'
            if md.get('emit'):
                mat['emissiveFactor'] = [float(min(1, c)) for c in md['emit']]
            attrs = {'POSITION': acc(Py, 'VEC3', True), 'NORMAL': acc(Ny, 'VEC3')}
            if md.get('tex'):
                if md['tex'] not in images:
                    js.setdefault('images', []).append({'bufferView': view(open(md['tex'], 'rb').read()),
                                                        'mimeType': 'image/png'})
                    js.setdefault('samplers', [{'wrapS': 10497, 'wrapT': 10497}])
                    js.setdefault('textures', []).append({'source': len(js['images']) - 1, 'sampler': 0})
                    images[md['tex']] = len(js['textures']) - 1
                mat['pbrMetallicRoughness']['baseColorTexture'] = {'index': images[md['tex']]}
                attrs['TEXCOORD_0'] = acc(np.stack([U[:, 0], 1 - U[:, 1]], 1), 'VEC2')
            js['materials'].append(mat)
            js['meshes'].append({'primitives': [{'attributes': attrs, 'material': len(js['materials']) - 1}]})
            js['nodes'].append({'mesh': len(js['meshes']) - 1, 'name': str(key)[-60:]})
            js['scenes'][0]['nodes'].append(len(js['nodes']) - 1)
        while len(blob) % 4:
            blob.append(0)
        js['buffers'].append({'byteLength': len(blob)})
        jb = json.dumps(js, separators=(',', ':')).encode()
        jb += b' ' * ((4 - len(jb) % 4) % 4)
        with open(path, 'wb') as f:
            f.write(struct.pack('<III', 0x46546C67, 2, 12 + 8 + len(jb) + 8 + len(blob)))
            f.write(struct.pack('<II', len(jb), 0x4E4F534A)); f.write(jb)
            f.write(struct.pack('<II', len(blob), 0x004E4942)); f.write(blob)
        return {'prims': self.n_prims, 'materials': len(self.groups), 'triangles': int(ntri),
                'images': len(images), 'bytes': 28 + len(jb) + len(blob)}
