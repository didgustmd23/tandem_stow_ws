#!/bin/bash
# 운영자 요청을 운영자 자격(enclave /tandem_stow/operator)으로 보낸다(docs/control-auth.md).
# 보안을 켠 운영(TS_SECURITY=1)에서 작업 관리의 운영자 서비스(전체 정지, 보류·재검토, 작업 취소, 통로 가중치, 사후 조치)는
# 이 자격으로만 닿는다. 보안을 끄면 명령을 그대로 실행한다.
#
#   bash scripts/op.sh ros2 service call /fleet/safe_stop/request ts_interfaces/srv/RequestSafeStop "{...}"
#   bash scripts/op.sh python3 scripts/post_action.py ...
source "$(dirname "$0")/env.sh"
[ $# -gt 0 ] || { sed -n '2,7p' "$0"; exit 2; }
exec $(ts_sec operator) "$@"
