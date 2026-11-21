#!/bin/bash
# 설치된 Mesa(libgallium)와 같은 빌드의 디버그 기호를 받아 사용자 폴더(~/.cache/ts_debug)에 둔다.
# 기호가 있으면 scripts/trace_gz_gdb.sh 와 scripts/count_gz_calls.sh 가 Mesa 드라이버 안의 함수 이름을 본다.
# 패키지를 설치하지 않고 sudo도 쓰지 않는다: 우분투의 디버그 패키지(.ddeb)를 받아 필요한 파일 하나만 꺼낸다.
# 사용: scripts/get_mesa_symbols.sh
LIB=$(ls /usr/lib/x86_64-linux-gnu/libgallium-*.so 2>/dev/null | head -1)
[ -n "$LIB" ] || { echo "libgallium을 찾지 못했다"; exit 1; }
PKG=$(dpkg -S "$LIB" | cut -d: -f1)
VER=$(dpkg-query -W -f='${Version}' "$PKG")
ID=$(readelf -n "$LIB" | awk '/Build ID/ {print $3}')
OUT=~/.cache/ts_debug/.build-id/${ID:0:2}/${ID:2}.debug
echo "$PKG $VER, 빌드 ID $ID"
if [ ! -s "$OUT" ]; then
  mkdir -p "$(dirname "$OUT")"
  T=$(mktemp -d)
  # 기호 서버(debuginfod.ubuntu.com)는 큰 파일을 받는 도중 연결이 끊겨, 디버그 패키지 저장소에서 받는다
  URL="http://ddebs.ubuntu.com/pool/main/m/mesa/${PKG}-dbgsym_${VER}_amd64.ddeb"
  echo "받는 중: $URL"
  curl -sS --fail --retry 3 --max-time 600 -o "$T/sym.ddeb" "$URL" && dpkg-deb -x "$T/sym.ddeb" "$T/x" \
    && cp "$T/x/usr/lib/debug/.build-id/${ID:0:2}/${ID:2}.debug" "$OUT"
  rm -rf "$T"
fi
[ -s "$OUT" ] || { echo "기호를 받지 못했다"; exit 1; }
[ "$(readelf -n "$OUT" | awk '/Build ID/ {print $3}')" = "$ID" ] || { echo "빌드 ID가 다르다"; exit 1; }
echo "기호 파일: $OUT ($(du -h "$OUT" | cut -f1)), d3d12 드라이버 함수 $(nm -C "$OUT" | grep -c ' [tT] d3d12_')개"
