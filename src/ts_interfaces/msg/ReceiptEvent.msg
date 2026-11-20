# 입고 사건: 등록된 입고 지점에 물품 하나가 도착했다. 발행: 입고 지점의 감지 장치, 수신: 작업 관리(ts_operations).
# 토픽 /inbound/receipts (늦게 뜬 수신자도 받도록 transient local).
# 같은 receipt_event_id는 몇 번을 받아도 작업을 하나만 만든다(설계 7.12절).
# 지금은 시뮬레이션의 유입 장치가 상자를 작업대에 올려놓을 때 발행한다. 설계에서는 B·C의 인식이 내는 관측이다.

string receipt_event_id          # 입고 사건의 고유 ID
string object_id                 # 물품 ID
string station_id                # 입고 지점 ID(예: IB-01)
builtin_interfaces/Time stamp    # 도착 시각
