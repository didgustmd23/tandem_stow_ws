#!/bin/bash
# 발신자 인증 1단계의 키 저장소를 만든다(docs/auth-design.md 5.4절).
#
#   bash scripts/security_setup.sh            # 없으면 만든다(있으면 그대로 두고 지문만 확인)
#   bash scripts/security_setup.sh --renew    # 지우고 새로 만든다(새 CA: 앞의 인증서는 모두 쓸 수 없게 된다)
#
# 하는 일: 키 저장소(기본 ~/.ros/tandem_stow_keystore, TS_KEYSTORE로 바꾼다) → enclave(config/security/permissions.yaml의
# 이름마다 /tandem_stow/<이름>) → 거버넌스·권한을 원본(config/security)에서 만들어 권한 CA로 서명 → 비밀 키를 이 사용자만 읽게
# (ros2 security는 누구나 읽을 수 있게 만든다) → 거버넌스 지문(SHA-256)을 남긴다.
# create_enclave가 만드는 기본 권한(모든 토픽 허용)은 반드시 덮어쓴다. 키 저장소는 작업공간 밖이다: 깃에 넣지 않는다.
# 권한은 도메인 번호(ROS_DOMAIN_ID)에 묶인다. 도메인을 바꾸면 --renew로 다시 만든다.
set -e
TS_WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source "$TS_WS/scripts/env.sh" >/dev/null 2>&1 || true
KS=${TS_KEYSTORE:-$HOME/.ros/tandem_stow_keystore}
DOMAIN=${ROS_DOMAIN_ID:-77}
R="python3 $TS_WS/scripts/security_render.py"

if [ "$1" = --renew ]; then
  rm -rf "$KS"
fi
umask 077
if [ ! -d "$KS/enclaves" ]; then
  echo "[보안] 키 저장소를 만든다: $KS (도메인 $DOMAIN)"
  ros2 security create_keystore "$KS" > /dev/null
fi
SIGN_CERT="$KS/public/permissions_ca.cert.pem"
SIGN_KEY="$KS/private/permissions_ca.key.pem"
[ -f "$SIGN_KEY" ] || { echo "[보안] 권한 CA의 비밀 키가 없다($SIGN_KEY): 서명할 수 없다"; exit 1; }
sign() {  # 입력 xml → 출력 p7s (권한 CA로 서명, S/MIME)
  openssl smime -sign -in "$1" -text -out "$2" -signer "$SIGN_CERT" -inkey "$SIGN_KEY" 2>/dev/null
}

$R governance "$DOMAIN" > "$KS/enclaves/governance.xml"
sign "$KS/enclaves/governance.xml" "$KS/enclaves/governance.p7s"
for name in $($R enclaves); do
  E="$KS/enclaves/tandem_stow/$name"
  if [ ! -f "$E/cert.pem" ]; then
    ros2 security create_enclave "$KS" "/tandem_stow/$name" > /dev/null
  fi
  $R permissions "$DOMAIN" "$name" > "$E/permissions.xml"
  sign "$E/permissions.xml" "$E/permissions.p7s"
  echo "[보안] enclave /tandem_stow/$name: 권한 서명 $(openssl smime -verify -in "$E/permissions.p7s" -CAfile "$SIGN_CERT" -out /dev/null 2>&1 | tail -n 1)"
done
chmod -R go-rwx "$KS"
FP=$(sha256sum "$KS/enclaves/governance.xml" | cut -d' ' -f1)
echo "$FP" > "$KS/governance.sha256"
echo "[보안] 거버넌스 지문 $FP (원본 $($R fingerprint "$DOMAIN"))"
echo "[보안] 끝. 보안을 켜려면 TS_SECURITY=1 로 시연을 띄운다. 키 저장소 권한: $(stat -c %A "$KS")"
