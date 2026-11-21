#!/bin/bash
# Mesa D3D12 드라이버의 명령 서명 캐시 버그를 고친 Mesa를 사용자 폴더(~/.cache/ts_mesa)에 빌드한다.
# 버그와 조사 과정은 docs/nvidia-investigation.md. 고치는 것은 한 글자다:
#   src/gallium/drivers/d3d12/d3d12_cmd_signature.cpp 의 _mesa_hash_table_search(..., &key) → (..., key)
# sudo를 쓰지 않고 시스템의 Mesa는 그대로 둔다. 빌드 도구는 파이썬 가상환경(meson, ninja, mako)과,
# 우분투 패키지 파일을 받아 풀어 쓰는 것(bison, flex, m4, DirectX 헤더)으로 마련한다. 내려받는 곳은 PyPI,
# 우분투 저장소, archive.mesa3d.org 다. 처음 빌드에 2~3분 걸린다.
#
# 사용: scripts/build_patched_mesa.sh
# 빌드한 것은 EGL로 그릴 때만 쓰인다(GLX 쪽은 빌드하지 않는다). 가제보 서버를 EGL로 그리게 하고 이 Mesa를 쓰려면:
#   M=~/.cache/ts_mesa/install/lib/x86_64-linux-gnu
#   export LD_LIBRARY_PATH=$M GBM_BACKENDS_PATH=$M/gbm
#   export __EGL_VENDOR_LIBRARY_FILENAMES=~/.cache/ts_mesa/install/egl_vendor/50_mesa.json
#   MESA_EXTENSION_OVERRIDE= TS_GZ_ARGS=--headless-rendering scripts/count_gz_calls.sh <로봇> 30
# 프로젝트의 기본 실행은 이 Mesa를 쓰지 않는다. 기본은 scripts/env.sh 의 우회 설정(간접 그리기 확장 숨김)이다.
B=~/.cache/ts_mesa
LOG=$B/build.log
mkdir -p $B/dl $B/tools; rm -f $B/done $B/failed
exec > >(tee "$LOG") 2>&1
fail() { echo "[실패] $1"; touch $B/failed; exit 1; }
step() { echo; echo "===== $1 ($(date +%H:%M:%S))"; }

step "1. 빌드 도구"
if [ ! -x $B/venv/bin/meson ]; then
  python3 -m venv $B/venv || fail "가상환경을 만들지 못했다(python3-venv 없음?)"
  $B/venv/bin/pip install -q --disable-pip-version-check meson ninja mako pyyaml packaging || fail "pip 설치 실패"
fi
cd $B/dl
for p in bison flex m4 directx-headers-dev libfl-dev libfl2; do
  ls ${p}_*.deb >/dev/null 2>&1 || apt-get download $p 2>&1 | tail -1
done
for d in *.deb; do dpkg-deb -x "$d" $B/tools; done
export PATH=$B/venv/bin:$B/tools/usr/bin:$PATH
export BISON_PKGDATADIR=$B/tools/usr/share/bison
export M4=$B/tools/usr/bin/m4
# 풀어 놓은 DirectX 헤더의 위치를 pkg-config에 알려 준다(.pc 파일의 /usr 를 실제 위치로)
mkdir -p $B/tools/pc
for pc in $(find $B/tools -name "DirectX-Headers.pc"); do sed "s#^prefix=.*#prefix=$B/tools/usr#" "$pc" > $B/tools/pc/DirectX-Headers.pc; done
export PKG_CONFIG_PATH=$B/tools/pc
echo "meson $(meson --version), ninja $(ninja --version), $(bison --version | head -1), $(flex --version), DirectX-Headers $(pkg-config --modversion DirectX-Headers 2>&1)"

step "2. 소스"
cd $B
if [ ! -d mesa-25.2.8 ]; then
  [ -s dl/mesa-25.2.8.tar.xz ] || curl -sS --fail --retry 3 --max-time 900 -o dl/mesa-25.2.8.tar.xz https://archive.mesa3d.org/mesa-25.2.8.tar.xz || fail "소스를 받지 못했다"
  tar xf dl/mesa-25.2.8.tar.xz || fail "압축 풀기 실패"
fi
F=mesa-25.2.8/src/gallium/drivers/d3d12/d3d12_cmd_signature.cpp
echo "고치기 전: $(grep -n '_mesa_hash_table_search' $F)"
cp -n $F $F.orig
sed -i 's|_mesa_hash_table_search(ctx->cmd_signature_cache, &key);|_mesa_hash_table_search(ctx->cmd_signature_cache, key);|' $F
echo "고친 뒤:   $(grep -n '_mesa_hash_table_search' $F)"
diff -u $F.orig $F | head -12
grep -q '_mesa_hash_table_search(ctx->cmd_signature_cache, key);' $F || fail "고칠 줄을 찾지 못했다"

step "3. 구성"
# softpipe를 함께 넣는 이유: 이것이 없으면 EGL의 장치 목록에 소프트웨어 장치가 없어 d3d12가 잡히지 않는다(가제보가 "No EGL devices found"로 죽는다).
cd $B/mesa-25.2.8
rm -rf build
meson setup build -Dprefix=$B/install -Dbuildtype=debugoptimized \
  -Dgallium-drivers=d3d12,softpipe -Dvulkan-drivers= -Dplatforms= -Dglx=disabled -Degl=enabled -Dgbm=enabled \
  -Dllvm=disabled -Dgles1=disabled -Dgles2=enabled -Dglvnd=enabled \
  -Dvideo-codecs= -Dgallium-va=disabled -Dgallium-vdpau=disabled -Dmicrosoft-clc=disabled \
  -Dvalgrind=disabled -Dlibunwind=disabled -Dlmsensors=disabled -Dzstd=enabled 2>&1 | tail -45
[ -f build/build.ninja ] || fail "구성 실패"

step "4. 빌드"
ninja -C build -j 12 2>&1 | grep -v "^\[" | tail -25
ninja -C build install > $B/install.log 2>&1 || { tail -20 $B/install.log; fail "빌드 또는 설치 실패"; }

step "5. 결과"
# EGL 공급자 목록 파일: 이 Mesa의 libEGL_mesa를 가리킨다(__EGL_VENDOR_LIBRARY_FILENAMES 로 지정해 쓴다)
mkdir -p $B/install/egl_vendor
echo "{\"file_format_version\":\"1.0.0\",\"ICD\":{\"library_path\":\"$B/install/lib/x86_64-linux-gnu/libEGL_mesa.so.0\"}}" > $B/install/egl_vendor/50_mesa.json
find $B/install -name "libgallium*.so" -o -name "libEGL_mesa.so.0" -o -name "libgbm.so.1" -o -name "50_mesa.json" | sed "s#$B/##"
touch $B/done
echo "[완료] $(date +%H:%M:%S)"
