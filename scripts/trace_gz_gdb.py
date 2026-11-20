"""GDB 안에서 도는 추적 스크립트: 가제보 서버가 운영체제에서 메모리를 새로 받아 오는 순간마다 호출 경로를 모은다.

scripts/trace_gz_gdb.sh 가 `gdb -x` 로 불러 쓴다. 직접 실행하지 않는다.

힙 추적 도구(heaptrack)를 붙이면 가제보 서버가 시작하다가 죽어서(Segmentation fault) 쓸 수 없었다. 대신 이렇게 한다:
프로세스의 메모리가 계속 는다는 것은 누군가 계속 운영체제에서 메모리를 받아 온다는 뜻이다(mmap, brk, mprotect로 힙 확장).
그 순간의 호출 경로를 모으면, 가장 자주·가장 많이 받아 오는 경로가 풀지 않고 쌓는 쪽이다.
(풀었다가 다시 받는 경로도 섞일 수 있으므로, 결과는 "누가 메모리를 늘리는가"이지 "누가 안 푸는가"의 직접 증거는 아니다.)
"""
import collections
import os

import gdb

stacks = collections.defaultdict(lambda: [0, 0])      # 호출 경로 -> [횟수, 바이트]
DEPTH = 28


def describe(frame):
    name = frame.name()
    lib = gdb.solib_name(frame.pc())
    lib = os.path.basename(lib) if lib else 'ruby'
    return f'{name or "??"} [{lib}]'


class Grow(gdb.Breakpoint):
    """메모리를 받아 오는 함수에 건다. 멈추지 않고 호출 경로만 적는다."""

    def __init__(self, symbol, size_reg, want=None):
        super().__init__(symbol, internal=True)
        self.symbol, self.size_reg, self.want = symbol, size_reg, want

    def stop(self):
        try:
            if self.want and not self.want():
                return False
            size = int(gdb.parse_and_eval(self.size_reg)) if self.size_reg else 0
            path, frame = [], gdb.newest_frame().older()
            while frame is not None and len(path) < DEPTH:
                path.append(describe(frame))
                frame = frame.older()
            entry = stacks[(self.symbol, tuple(path))]
            entry[0] += 1
            entry[1] += max(size, 0)
        except gdb.error:
            pass
        return False


def install():
    # mmap: 큰 덩어리와 새 힙 구역. rsi = 길이. 파일을 올리는 것(fd >= 0)은 빼고 익명 메모리만 본다(r8 = fd)
    Grow('mmap64', '$rsi', lambda: int(gdb.parse_and_eval('(int)$r8')) < 0)
    # mprotect로 읽기·쓰기를 여는 것: 스레드별 힙이 자랄 때 쓴다. rsi = 길이, rdx = 권한(3 = 읽기|쓰기)
    Grow('mprotect', '$rsi', lambda: int(gdb.parse_and_eval('(int)$rdx')) == 3)
    Grow('brk', None)                                  # 주 힙이 자랄 때
    print('[gdb] 추적 지점을 걸었다: mmap64(익명), mprotect(읽기·쓰기), brk', flush=True)


def report(path):
    rows = sorted(stacks.items(), key=lambda kv: -kv[1][1] if kv[1][1] else -kv[1][0])
    total = sum(v[1] for v in stacks.values())
    with open(path, 'w') as f:
        f.write(f'# 메모리를 받아 온 호출 경로 {len(rows)}가지, 합계 {total / 1e6:.1f} MB\n')
        for (symbol, frames), (count, size) in rows[:25]:
            f.write(f'\n== {symbol}: {count}회, {size / 1e6:.2f} MB\n')
            for line in frames:
                f.write(f'    {line}\n')
    print(f'[gdb] 호출 경로 {len(rows)}가지, 합계 {total / 1e6:.1f} MB → {path}', flush=True)
