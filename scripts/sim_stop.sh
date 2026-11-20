#!/bin/bash
# 이 프로젝트의 시뮬레이션 프로세스를 모두 종료한다.
#
# 프로세스 이름으로 고르면 놓치는 것이 생긴다(시계 중계·센서 중계 노드가 남아 /clock 발행자가
# 세 벌이 되고 시계가 뒤로 튀었다). 그래서 실행 환경으로 고른다: scripts/env.sh로 띄운 프로세스는
# 모두 GZ_PARTITION=tandem_stow를 갖고 있으므로, 그 환경을 가진 프로세스를 전부 종료한다.
# 다른 작업공간(다른 파티션)의 실행은 건드리지 않는다.

# 한 번에 하나만 돈다. 시연 스크립트들은 종료 신호를 받으면 이 스크립트를 부르는데, 이 스크립트가 바로 그 신호를
# 보내므로 종료 도중에 두 번째가 겹쳐 뜬다. 겹친 쪽이 늦게까지 남아 있으면 그 사이 새로 띄운 실행까지 죽인다.
exec 9>/tmp/tandem_stow_sim_stop.lock
flock -n 9 || { echo "이미 종료 중이다"; exit 0; }

PARTITION=${GZ_PARTITION:-tandem_stow}
# 이 스크립트가 띄우는 보조 프로세스(tr, grep 등)가 같은 환경을 물려받아 스스로 대상에 잡히지 않게 한다
export -n GZ_PARTITION

targets() {
  for d in /proc/[0-9]*; do
    pid=${d#/proc/}
    [ "$pid" = "$$" ] || [ "$pid" = "$PPID" ] && continue
    [ -r "$d/environ" ] || continue        # 다른 사용자의 프로세스는 읽을 수 없으니 건너뛴다
    { tr '\0' '\n' < "$d/environ"; } 2>/dev/null | grep -qx "GZ_PARTITION=$PARTITION" && echo "$pid"
  done
}

# ROS 통신 계층(Fast DDS)이 /dev/shm에 남긴 공유 메모리 파일을 지운다.
# 프로세스를 강제 종료하면 이 파일이 남고, 쌓이면(1,000개 넘게 쌓인 것을 관찰) 새로 뜨는 노드가
# 응답하지 않거나 서비스 응답이 유실되는 일이 늘었다(AMCL이 뜨지 않음, 상태 전환 응답 유실).
# 이 사용자의 다른 ROS 프로세스가 하나라도 살아 있으면 그쪽이 쓰는 중일 수 있으므로 건드리지 않는다.
clean_shm() {
  pgrep -u "$(id -u)" -f "/opt/ros/|gz sim" >/dev/null && return
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
}

pids=$(targets)
[ -z "$pids" ] && { clean_shm; echo "실행 중인 시뮬레이션 없음"; exit 0; }
kill -INT $pids 2>/dev/null
# sim_fleet.sh의 정리 단계(약 5초)가 끝날 때까지 기다린다
for i in 1 2 3 4 5 6 7 8 9 10; do sleep 1; [ -z "$(targets)" ] && break; done
left=$(targets)
[ -n "$left" ] && kill -9 $left 2>/dev/null
for i in 1 2 3 4 5 6; do sleep 1; [ -z "$(targets)" ] && break; done
left=$(targets)
if [ -n "$left" ]; then echo "종료되지 않은 프로세스:"; ps -o pid,args -p $left | cut -c1-100; exit 1; fi
clean_shm
echo "시뮬레이션 종료됨 ($(echo "$pids" | wc -w)개 프로세스)"
