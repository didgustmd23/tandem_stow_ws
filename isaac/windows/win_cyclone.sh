#!/bin/bash
# Windows 쪽(Isaac) Cyclone DDS 설정을 표준 출력으로 낸다. run_robot.bat이 실행할 때마다 불러 파일로 받는다.
# WSL은 NAT라 멀티캐스트 탐색이 안 되므로 서로의 주소를 상대(Peer)로 적는다. Windows 쪽 주소는 WSL의 기본 게이트웨이,
# 상대는 WSL eth0 주소다. WSL 주소는 재시작마다 바뀔 수 있어 고정 파일로 두지 않는다. WSL 쪽은 isaac/isaac_env.sh
GW=$(ip route | awk '/^default/ {print $3; exit}')
ME=$(ip -4 -o addr show eth0 | awk '{print $4}' | cut -d/ -f1)
cat <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces><NetworkInterface address="$GW"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>
      <Peers><Peer address="$ME"/></Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
