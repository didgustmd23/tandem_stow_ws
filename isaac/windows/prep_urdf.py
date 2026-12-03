"""펼친 로봇 URDF를 Windows의 Isaac이 읽을 수 있게 바꾼다(isaac/windows/setup.sh가 부른다).

- package:// · file:// 메시를 메시 폴더로 복사하고(DAE가 참조하는 텍스처까지 같은 폴더째) 경로를 Windows 절대 경로로 바꾼다.
- 가제보 전용 요소(<gazebo>, <ros2_control>)는 가져오기에 필요 없어 지운다.

사용: python3 prep_urdf.py <펼친 URDF> <출력 URDF> <메시 폴더(WSL 경로)> <같은 폴더의 Windows 경로(C:/...)>
"""
import os
import re
import shutil
import subprocess
import sys

src_path, out_path, mesh_dir, mesh_win = sys.argv[1:5]
src = open(src_path).read()
_prefix = {}


def share(pkg):
    if pkg not in _prefix:
        _prefix[pkg] = subprocess.check_output(['ros2', 'pkg', 'prefix', pkg]).decode().strip()
    return f'{_prefix[pkg]}/share/{pkg}'


def repl(m):
    url = m.group(1)
    if url.startswith('package://'):
        pkg, rel = url[len('package://'):].split('/', 1)
        path = f'{share(pkg)}/{rel}'
    else:
        path = url[len('file://'):]
    sub = path.split('/share/', 1)[1] if '/share/' in path else os.path.basename(path)
    dst = os.path.join(mesh_dir, sub)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    srcdir = os.path.dirname(path)
    for f in os.listdir(srcdir):
        fp = os.path.join(srcdir, f)
        if os.path.isfile(fp) and not os.path.exists(os.path.join(os.path.dirname(dst), f)):
            shutil.copy(fp, os.path.dirname(dst))
    return f'filename="{mesh_win}/{sub}"'


out = re.sub(r'filename="((?:package|file)://[^"]+)"', repl, src)
out = re.sub(r'<gazebo[^>]*>.*?</gazebo>', '', out, flags=re.S)
out = re.sub(r'<ros2_control[^>]*>.*?</ros2_control>', '', out, flags=re.S)
open(out_path, 'w').write(out)
n = sum(len(f) for _, _, f in os.walk(mesh_dir))
print(f'[prep_urdf] {out_path}, 메시 폴더 파일 {n}개')
