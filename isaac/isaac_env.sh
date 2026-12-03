# Isaac Sim(Windows)과 잇는 WSL 쪽 통신 환경. source로 쓴다(isaac/nav_isaac.sh, isaac/manip_isaac.sh).
# WSL은 NAT라 멀티캐스트 탐색이 안 되므로 Cyclone DDS의 상대 주소(Windows 쪽 = WSL의 기본 게이트웨이)를 적은 설정을
# 그때그때 만든다. WSL 노드끼리도 서로 찾게 자기 eth0 주소도 적는다. 도메인은 가제보 실행(77)과 섞이지 않게 78.
# Windows 쪽 설정은 isaac/windows/run_robot.bat이 실행할 때마다 isaac/windows/win_cyclone.sh로 만든다
# (WSL 주소는 재시작마다 바뀔 수 있다). 처음 준비는 isaac/windows/README.md.
# 수신 버퍼: 집게 카메라 깊이 영상(약 150 KB)을 받으려고 2 MB 이상을 요구한다(기본 크기로는 큰 영상이 거의 다 사라졌다,
# 2026-12-03). 리눅스 상한(net.core.rmem_max, 이 PC 4 MB) 안이라 시스템 설정은 바꾸지 않는다
# 참여자 번호 상한 120: 상대 주소로 탐색하면 상대 쪽 번호마다 포트를 두드리므로 상한이 프로세스 수보다 커야 한다. 두 로봇의 Nav2를
# 노드별 프로세스로 띄우면(isaac/ops_isaac.sh) 40을 넘어 "Failed to find a free participant index"로 노드가 뜨지 못했다(2026-12-03).
# Windows 쪽(isaac/windows/win_cyclone.sh)도 같은 값이어야 WSL의 큰 번호를 찾는다
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}
_TS_GW=$(ip route | awk '/^default/ {print $3; exit}')
_TS_ME=$(ip -4 -o addr show eth0 | awk '{print $4}' | cut -d/ -f1)
_TS_CFG=/tmp/ts_isaac_cyclone_$USER.xml
cat > "$_TS_CFG" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces><NetworkInterface name="eth0"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Internal>
      <SocketReceiveBufferSize min="2MB"/>
    </Internal>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>
      <Peers><Peer address="$_TS_GW"/><Peer address="$_TS_ME"/></Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
export CYCLONEDDS_URI=file://$_TS_CFG
source "$(dirname "${BASH_SOURCE[0]}")/../scripts/env.sh"      # 이미 정한 도메인·Cyclone 설정은 그대로 둔다
echo "[isaac_env] 도메인 $ROS_DOMAIN_ID, Windows 상대 $_TS_GW, WSL $_TS_ME"
