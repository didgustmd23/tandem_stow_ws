#!/usr/bin/env python3
"""지도 revision 채택(설계 7.12절, 시나리오 E-32).

지도 파일(maps/<이름>.yaml) 옆에 정보 파일(maps/<이름>.info.yaml)을 쓴다. 정보 파일에는 채택한 지도 revision과
그림 파일의 sha256이 들어간다. 작업 관리는 시작할 때와 배치를 다시 읽을 때 그림이 이 해시와 같은지, 배치 파일의
surveyed_maps에 적힌 revision과 같은지 본다. 다르면 새 단계를 막는다(MAP_MISMATCH 보류).

  python3 scripts/map_info.py maps/tandem_warehouse_slam.yaml            # 지금 상태 확인(아무것도 쓰지 않는다)
  python3 scripts/map_info.py maps/tandem_warehouse_slam.yaml --adopt    # 그림이 바뀌었으면 revision을 올려 채택한다

지도를 새로 만들었으면 채택한 뒤 지점 좌표(입고 지점·선반 정차 자세)를 새 지도에서 확인하고, 배치 파일의
surveyed_maps를 새 revision으로 고친 다음 /fleet/layout/reload를 부른다.
"""
import argparse
import datetime
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'ts_operations'))
from ts_operations.locations import image_sha256, info_path  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('map_yaml')
    parser.add_argument('--adopt', action='store_true', help='그림이 바뀌었으면 revision을 올려 채택한다')
    parser.add_argument('--note', default='', help='채택 사유(정보 파일에 남긴다)')
    args = parser.parse_args()
    path = info_path(args.map_yaml)
    info = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            info = yaml.safe_load(f) or {}
    actual = image_sha256(args.map_yaml)
    if info.get('image_sha256') == actual:
        print(f'{path}: revision {info.get("map_revision")} 그대로(그림 해시 같음)')
        return 0
    if not args.adopt:
        print(f'{path}: 그림이 채택한 revision {info.get("map_revision")}과 다르다. --adopt로 채택한다')
        return 1
    revision = int(info.get('map_revision', 0)) + 1
    with open(path, 'w', encoding='utf-8') as f:
        f.write('# scripts/map_info.py가 쓴다. 지도 revision과 그림 해시(설계 7.12절). 손으로 고치지 않는다\n')
        yaml.safe_dump(dict(map_revision=revision, image_sha256=actual, adopted=datetime.date.today().isoformat(),
                            note=args.note or info.get('note', '')), f, allow_unicode=True, sort_keys=False)
    print(f'{path}: revision {revision} 채택. 지점 좌표를 확인한 뒤 배치 파일의 surveyed_maps를 {revision}으로 고친다')
    return 0


if __name__ == '__main__':
    sys.exit(main())
