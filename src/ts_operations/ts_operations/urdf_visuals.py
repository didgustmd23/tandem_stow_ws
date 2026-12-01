"""URDF(robot_description)에서 링크별 시각 요소를 뽑는다. 관제 화면의 "실제 메시" 스킨이 쓴다. ROS에 기대지 않는다.

결과: {링크: [시각 요소]}. 시각 요소는
  dict(kind='mesh', url, scale=[sx, sy, sz], xyz, rpy, rgba)   메시 파일(DAE·STL)
  dict(kind='box', size=[x, y, z], xyz, rpy, rgba)
  dict(kind='cylinder', radius, length, xyz, rpy, rgba)       축은 링크의 z(URDF 규약)
  dict(kind='sphere', radius, xyz, rpy, rgba)
xyz·rpy는 링크 프레임 기준 원점(URDF의 <origin>), rgba는 재질 색(없으면 None).
메시 경로(package://·file://)는 화면이 받을 주소(/mesh/<패키지>/<경로>)로 바꾸고, 실제 파일 위치는 따로 돌려준다
(중계 노드는 이 목록에 있는 파일만 내준다).
"""
import os
import xml.etree.ElementTree as ET


def _floats(text, n, default):
    try:
        vals = [float(v) for v in (text or '').split()]
    except ValueError:
        return list(default)
    return vals if len(vals) == n else list(default)


def mesh_location(filename, share_of):
    """메시 파일 이름 → (화면 주소, 실제 경로). share_of(패키지) → 그 패키지의 share 디렉터리(없으면 None).
    풀 수 없으면 (None, None)."""
    if filename.startswith('package://'):
        rest = filename[len('package://'):]
        pkg, _, rel = rest.partition('/')
        share = share_of(pkg)
        if not share or not rel:
            return None, None
        return f'/mesh/{pkg}/{rel}', os.path.join(share, rel)
    path = filename[len('file://'):] if filename.startswith('file://') else filename
    if not os.path.isabs(path):
        return None, None
    # .../share/<패키지>/<경로> 꼴이면 패키지 이름으로 주소를 만든다
    parts = path.split('/')
    if 'share' in parts:
        i = len(parts) - 1 - parts[::-1].index('share')
        if i + 2 < len(parts):
            pkg, rel = parts[i + 1], '/'.join(parts[i + 2:])
            return f'/mesh/{pkg}/{rel}', path
    return None, None


def parents(urdf_xml):
    """URDF 문자열 → {자식 링크: 부모 링크}(관절 기준)."""
    root = ET.fromstring(urdf_xml)
    out = {}
    for j in root.findall('joint'):
        p, c = j.find('parent'), j.find('child')
        if p is not None and c is not None:
            out[c.get('link')] = p.get('link')
    return out


def mount_label(link, parent_of):
    """카메라 같은 링크가 어디에 달렸는지 사람이 읽을 이름으로: 손목 / 팔 / 몸통."""
    seen, cur = set(), link
    while cur in parent_of and cur not in seen:
        seen.add(cur)
        cur = parent_of[cur]
        if 'tool0' in cur or 'wrist' in cur or 'flange' in cur:
            return '손목'
        if 'upper_arm' in cur or 'forearm' in cur or 'shoulder' in cur:
            return '팔'
    return '몸통'


def parse(urdf_xml, share_of):
    """URDF 문자열 → (링크별 시각 요소, {화면 주소: 실제 경로})."""
    root = ET.fromstring(urdf_xml)
    named = {}
    for m in root.findall('material'):
        c = m.find('color')
        if c is not None and m.get('name'):
            named[m.get('name')] = _floats(c.get('rgba'), 4, (0.7, 0.7, 0.7, 1.0))
    links, files = {}, {}
    for link in root.findall('link'):
        out = []
        for vis in link.findall('visual'):
            origin = vis.find('origin')
            xyz = _floats(origin.get('xyz') if origin is not None else None, 3, (0, 0, 0))
            rpy = _floats(origin.get('rpy') if origin is not None else None, 3, (0, 0, 0))
            rgba = None
            mat = vis.find('material')
            if mat is not None:
                c = mat.find('color')
                rgba = _floats(c.get('rgba'), 4, (0.7, 0.7, 0.7, 1.0)) if c is not None else named.get(mat.get('name'))
            geom = vis.find('geometry')
            shape = list(geom)[0] if geom is not None and len(geom) else None
            if shape is None:
                continue
            item = dict(xyz=xyz, rpy=rpy, rgba=rgba)
            if shape.tag == 'mesh':
                url, path = mesh_location(shape.get('filename', ''), share_of)
                if url is None:
                    continue
                files[url] = path
                item.update(kind='mesh', url=url, scale=_floats(shape.get('scale'), 3, (1, 1, 1)))
            elif shape.tag == 'box':
                item.update(kind='box', size=_floats(shape.get('size'), 3, (0.1, 0.1, 0.1)))
            elif shape.tag == 'cylinder':
                item.update(kind='cylinder', radius=float(shape.get('radius', 0.05)), length=float(shape.get('length', 0.1)))
            elif shape.tag == 'sphere':
                item.update(kind='sphere', radius=float(shape.get('radius', 0.05)))
            else:
                continue
            out.append(item)
        if out:
            links[link.get('name')] = out
    return links, files
