// 최종 구동 게이트: 로봇 한 대의 주행 명령이 차체로 나가기 전에 거치는 마지막 관문 (설계 A 계층, 9.3절).
//
//   주행 계획(Nav2)·정밀 정차 서버  ──cmd_vel_request──▶  [이 노드]  ──cmd_vel──▶  차체(Clearpath twist_mux)
//
// 하는 일
//   1. 구동 잠금: 잠금이 하나라도 걸려 있으면 들어오는 주행 명령을 버리고 0을 내보낸다.
//      잠금은 주체별로 따로 센다(인계 잠금 handover, 적재 이상 보호 잠금 protection:load 등).
//      한 주체가 풀어도 다른 주체의 잠금이 남아 있으면 계속 잠겨 있다.
//   2. 실제 정지 확인: "정지를 요청했다"와 "실제로 멈췄다"를 구분한다. 바퀴 오도메트리의 속도가
//      정지 기준 아래로 일정 시간 유지돼야 STOPPED로 낸다. 오도메트리가 오래되면 UNKNOWN이다.
//   3. 명령 끊김 감시: 주행 명령이 끊기면(보내던 쪽이 죽음) 0을 내보내 차체를 세운다.
//   4. 속도 상한: 상한을 넘는 명령은 잘라 낸다.
//   5. 시간 유효성(설계 7.6절, 계약 4절 "시뮬레이션 시간이 무효이면 drive_allowed false"): /fleet/time_validity가 VALID가
//      아니거나 3초 넘게 끊기면 잠금과 같이 주행 명령을 막는다(구동 상태의 잠금 주체에 "time"으로 보인다).
//      시계 감시가 없어도 정상으로 추정하지 않는다. 실제 정지(STOPPED) 보고는 그대로 한다.
//   기한은 CLOCK_BOOTTIME(절전 시간 포함)으로 잰다(설계 6절).
//
// 이 프로젝트의 주행 명령 발행자(Nav2의 충돌 감시 출력, 정밀 정차 서버)는 모두 cmd_vel_request로 낸다.
// cmd_vel에 직접 쓰는 것은 이 노드뿐이다. 다만 사람이 cmd_vel에 직접 쓰는 것까지 막지는 못한다
// (차체 쪽 twist_mux가 표준 부품이라 그 안에 넣지 않았다).
#include <time.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <vector>
#include <utility>
#include <set>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ts_interfaces/msg/actuation_state.hpp>
#include <ts_interfaces/msg/time_validity.hpp>
#include <ts_interfaces/srv/set_drive_lock.hpp>

using geometry_msgs::msg::TwistStamped;
using ts_interfaces::msg::ActuationState;
using ts_interfaces::msg::TimeValidity;
using ts_interfaces::srv::SetDriveLock;

class DriveGate : public rclcpp::Node
{
public:
  DriveGate() : Node("drive_gate")
  {
    std::string ns = get_namespace();
    robot_id_ = declare_parameter<std::string>("robot_id", ns.empty() ? "" : ns.substr(1));
    input_timeout_ = declare_parameter<double>("input_timeout", 0.5);        // 명령이 이만큼 끊기면 0을 낸다(s)
    odom_timeout_ = declare_parameter<double>("odom_timeout", 1.0);          // 오도메트리가 이만큼 오래되면 UNKNOWN(s)
    // 정지 판정(개발 초깃값): 이 속도 아래로 stop_hold초 유지되면 STOPPED, move_* 위로 올라가면 다시 MOVING.
    // 두 기준을 띄워 둔 이유: 정지한 차체도 팔이 움직이면 조금 흔들려, 기준이 하나면 정지와 이동 사이를 오간다.
    stop_linear_ = declare_parameter<double>("stop_linear_mps", 0.01);
    stop_angular_ = declare_parameter<double>("stop_angular_radps", 0.02);
    move_linear_ = declare_parameter<double>("move_linear_mps", 0.04);
    move_angular_ = declare_parameter<double>("move_angular_radps", 0.08);
    stop_hold_ = declare_parameter<double>("stop_hold", 0.5);
    max_linear_ = declare_parameter<double>("max_linear_mps", 1.0);
    max_angular_ = declare_parameter<double>("max_angular_radps", 2.0);
    // 시험용 고장 주입. 실행 중에 ros2 param set으로 바꾼다. 1.0 / 0.0이 "주입 없음"이다.
    // allow_fault_injection(시작할 때만 정한다)이 켜져 있을 때만 받는다. 꺼져 있으면 값이 무엇이든 쓰지 않는다:
    // 바깥 프로세스가 이 값을 바꿔 나가는 명령을 키울 수 있었다(docs/auth-design.md 9.2절)
    allow_fault_injection_ = declare_parameter<bool>("allow_fault_injection", false);
    declare_parameter<double>("inject_gain", 1.0);             // 나가는 명령에 곱한다(0.5 = 구동력이 절반)
    declare_parameter<double>("inject_delay_s", 0.0);          // 나가는 명령을 이만큼 늦춘다(s)
    // 실행 중 매개변수 변경은 받지 않는다(고장 주입을 켰을 때의 inject_*만 예외). 선언할 때는 막지 않는다
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          const bool inject = p.get_name().rfind("inject_", 0) == 0;
          if (has_parameter(p.get_name()) && !(allow_fault_injection_ && inject)) {
            result.successful = false;
            result.reason = "구동 게이트의 매개변수는 실행 중에 바꿀 수 없다: " + p.get_name();
            RCLCPP_ERROR(get_logger(), "매개변수 변경 거절: %s", p.get_name().c_str());
          }
        }
        return result;
      });
    if (allow_fault_injection_) {
      RCLCPP_WARN(get_logger(), "[시험용] 고장 주입을 받는다(allow_fault_injection). 운용에서는 끈다");
    }

    out_pub_ = create_publisher<TwistStamped>("cmd_vel", 10);
    state_pub_ = create_publisher<ActuationState>("actuation_state", 10);
    in_sub_ = create_subscription<TwistStamped>(
      "cmd_vel_request", 10, [this](TwistStamped::ConstSharedPtr msg) {onRequest(*msg);});
    // 정지 판정은 바퀴 오도메트리(차체 제어기의 엔코더 적분)로 한다. 위치 추정용 융합 결과(platform/odom/filtered)는
    // IMU 가속도를 적분해, 바퀴가 멈춰 있어도 팔이 짐을 들어 올리는 반동에 속도가 튄다(0.03~0.04 m/s): 그 튐으로
    // 인계 잠금 중 "실제 정지"가 풀려 조작이 중단된 적이 있다. 지키려는 조건은 "바퀴가 돌지 않는다"이다.
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "platform/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdom(*msg);});
    require_time_ = declare_parameter<bool>("require_time_validity", true);
    time_timeout_ = declare_parameter<double>("time_validity_timeout", 3.0);
    time_sub_ = create_subscription<TimeValidity>(
      "/fleet/time_validity", 10, [this](TimeValidity::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> guard(mutex_);
        time_state_ = msg->state;
        time_at_ = nowSec();
      });
    lock_srv_ = create_service<SetDriveLock>(
      "set_drive_lock",
      [this](const std::shared_ptr<SetDriveLock::Request> req, std::shared_ptr<SetDriveLock::Response> res) {onLock(*req, *res);});
    // 시뮬레이션 시계가 아니라 벽시계로 돈다: 시뮬레이션 시계가 멈춰도 잠금과 상태 발행은 계속돼야 한다
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {onTimer();});
    RCLCPP_INFO(get_logger(), "최종 구동 게이트 시작 (%s): cmd_vel_request → cmd_vel", robot_id_.c_str());
  }

private:
  // 감독용 단조 시계(CLOCK_BOOTTIME): 절전 시간도 센다(설계 6절)
  static double nowSec()
  {
    timespec ts{};
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
  }

  // 시간 유효성이 무효인가(mutex_를 쥔 채 부른다)
  bool timeBlocked(double now) const
  {
    return require_time_ && (time_state_ != TimeValidity::STATE_VALID || now - time_at_ > time_timeout_);
  }

  void onLock(const SetDriveLock::Request & req, SetDriveLock::Response & res)
  {
    if (req.holder.empty()) {
      res.accepted = false;
      res.message = "holder가 비어 있다";
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    bool was_locked = !holders_.empty();
    if (req.locked) {
      holders_.insert(req.holder);
    } else {
      holders_.erase(req.holder);
    }
    res.accepted = true;
    res.message = holders_.empty() ? "잠금 없음" : "잠금 " + std::to_string(holders_.size()) + "건";
    if (was_locked != !holders_.empty()) {
      RCLCPP_INFO(
        get_logger(), "구동 잠금 %s (%s가 %s)", holders_.empty() ? "해제" : "설정", req.holder.c_str(),
        req.locked ? "걸었다" : "풀었다");
    }
    if (!holders_.empty()) {publishZero();}
  }

  void onRequest(const TwistStamped & msg)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    last_input_ = nowSec();
    bool nonzero = std::abs(msg.twist.linear.x) > 1e-4 || std::abs(msg.twist.angular.z) > 1e-4;
    const bool time_blocked = timeBlocked(last_input_);
    if (!holders_.empty() || time_blocked) {
      if (nonzero) {
        ++blocked_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_, 5000, "구동이 잠겨 있어 주행 명령을 차단한다 (누적 %u건, 잠금: %s)", blocked_,
          holders_.empty() ? "time(시간 유효성 무효)" : holders_.begin()->c_str());
      }
      return;                                  // 0은 타이머가 계속 내보낸다
    }
    if (tampered_) {
      return;                                  // 구동 경로에 모르는 발행자가 있다: 0만 내보낸다(onTimer)
    }
    TwistStamped out = msg;
    passing_ = true;
    // 시험용 고장 주입(제어 이상 탐지 평가용, 허용했을 때만): 구동력 저하와 응답 지연
    double gain = allow_fault_injection_ ? get_parameter("inject_gain").as_double() : 1.0;
    double delay = allow_fault_injection_ ? get_parameter("inject_delay_s").as_double() : 0.0;
    // 속도 상한은 배율을 곱한 뒤에 자른다(전에는 자른 뒤에 곱해, 배율을 키우면 상한을 넘었다)
    out.twist.linear.x = std::clamp(msg.twist.linear.x * gain, -max_linear_, max_linear_);
    out.twist.angular.z = std::clamp(msg.twist.angular.z * gain, -max_angular_, max_angular_);
    if (delay > 0.0) {
      delayed_.emplace_back(nowSec() + delay, out);          // 타이머가 때가 된 것을 내보낸다
    } else {
      out_pub_->publish(out);
    }
  }

  void onOdom(const nav_msgs::msg::Odometry & msg)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    double now = nowSec();
    linear_ = std::hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y);
    angular_ = std::abs(msg.twist.twist.angular.z);
    last_odom_ = now;
    if (linear_ > move_linear_ || angular_ > move_angular_) {
      stopped_ = false;
      below_since_ = -1.0;
    } else if (linear_ < stop_linear_ && angular_ < stop_angular_) {
      if (below_since_ < 0.0) {below_since_ = now;}
      if (now - below_since_ >= stop_hold_) {stopped_ = true;}
    } else if (!stopped_) {
      below_since_ = -1.0;                     // 두 기준 사이: 멈춘 적이 없으면 아직 정지가 아니다
    }
  }

  void publishZero()
  {
    TwistStamped zero;
    zero.header.stamp = now();
    zero.header.frame_id = "base_link";
    out_pub_->publish(zero);
  }

  // 구동 경로의 발행자 감시. 차체로 가는 명령(cmd_vel → 명령 다중화 → platform/cmd_vel)과 구동 상태(actuation_state)에
  // 예상한 노드가 아닌 발행자가 있으면 가로채기로 본다. DDS 보안이 없으면 누구든 이 토픽에 쓸 수 있다: 바깥 프로세스가
  // 게이트를 건너뛰어 바퀴를 돌리거나, 거짓 "실제 정지 확인"을 내 상대 로봇이 팔을 움직이게 할 수 있다.
  // 막지는 못하므로 알아채고 안전한 쪽으로 멈춘다(그 뒤로는 0만 내고 구동 상태를 UNKNOWN으로 낸다). 다시 띄우기 전까지 유지한다.
  // 노드 이름은 속일 수 있지만, 같은 이름이 둘이면 그것도 가로채기로 본다.
  // 발견 직후에는 엔드포인트가 노드 이름 정보보다 먼저 도착해 이름이 _NODE_NAME_UNKNOWN_으로 보일 수 있다(정상 노드도
  // 그렇다). 그런 발행자는 unknown으로 따로 알리고, 호출하는 쪽이 같은 상태가 이어질 때만 가로채기로 확정한다.
  // 노드 정보를 내지 않는 바깥 발행자는 계속 이름이 없으므로 여전히 잡힌다.
  bool pathTampered(std::string & what, bool & unknown)
  {
    unknown = false;
    static const std::vector<std::pair<std::string, std::set<std::string>>> expected = {
      // cmd_vel_bridge: Clearpath의 Gazebo 중계(반대 방향 발행자). gz_bridge: 그 중계를 로봇당 하나로 합친 것(scripts/merge_bridges.py)
      {"cmd_vel", {"drive_gate", "cmd_vel_bridge", "gz_bridge"}},
      {"platform/cmd_vel", {"twist_mux"}},
      {"actuation_state", {"drive_gate"}},
    };
    const std::string ns = get_namespace();
    for (const auto & [topic, allowed] : expected) {
      std::map<std::string, int> seen;
      const auto full = get_node_topics_interface()->resolve_topic_name(topic);
      for (const auto & info : get_publishers_info_by_topic(full)) {
        const auto & name = info.node_name();
        if (info.node_namespace() != ns || !allowed.count(name) || ++seen[name] > 1) {
          what = full + "에 " + info.node_namespace() + "/" + name;
          if (name == "_NODE_NAME_UNKNOWN_") {
            unknown = true;
            continue;
          }
          unknown = false;   // 이름이 있는 낯선 발행자는 바로 확정
          return true;
        }
      }
    }
    return unknown;
  }

  void onTimer()
  {
    if (++check_tick_ % 20 == 0 && !tampered_) {     // 1초마다
      std::string what;
      bool unknown = false;
      const bool found = pathTampered(what, unknown);
      // 이름 없는 발행자는 UNKNOWN_CONFIRM_S초 연속일 때만 확정한다(발견 경쟁의 오탐을 거른다)
      unknown_streak_ = found && unknown ? unknown_streak_ + 1 : 0;
      if (found && (!unknown || unknown_streak_ >= UNKNOWN_CONFIRM_S)) {
        std::lock_guard<std::mutex> guard(mutex_);
        tampered_ = true;
        delayed_.clear();
        RCLCPP_ERROR(get_logger(), "구동 경로에 예상하지 않은 발행자: %s — 차체를 세우고 구동 상태를 UNKNOWN으로 낸다"
          "(다시 띄우기 전까지)", what.c_str());
      }
    }
    std::lock_guard<std::mutex> guard(mutex_);
    double now_s = nowSec();
    if (tampered_) {
      publishZero();
      passing_ = false;
    }
    const bool time_blocked = timeBlocked(now_s);
    if (time_blocked != time_blocked_) {
      time_blocked_ = time_blocked;
      if (time_blocked) {
        RCLCPP_WARN(get_logger(), "시간 유효성 무효(상태 %u, %.1f초 전 수신): 주행 명령을 막는다", time_state_,
          time_at_ > 0.0 ? now_s - time_at_ : -1.0);
      } else {
        RCLCPP_INFO(get_logger(), "시간 유효성 VALID: 주행 명령 차단을 푼다");
      }
    }
    while (!delayed_.empty() && delayed_.front().first <= now_s) {
      if (holders_.empty() && !time_blocked) {out_pub_->publish(delayed_.front().second);}   // 잠겼으면 밀린 명령도 버린다
      delayed_.pop_front();
    }
    if (!holders_.empty() || time_blocked) {
      publishZero();                           // 잠겨 있는 동안 계속 0을 낸다
      passing_ = false;
    } else if (passing_ && now_s - last_input_ > input_timeout_) {
      publishZero();                           // 명령이 끊겼다: 한 번 세우고, 다시 명령이 올 때까지 조용히 있는다
      passing_ = false;
      RCLCPP_WARN(get_logger(), "주행 명령이 %.1f초 끊겨 차체를 세운다", input_timeout_);
    }
    if (++tick_ % 2) {return;}                 // 상태는 10 Hz로 낸다
    ActuationState state;
    state.stamp = now();
    state.robot_id = robot_id_;
    bool odom_fresh = last_odom_ > 0.0 && now_s - last_odom_ <= odom_timeout_;
    if (!odom_fresh || tampered_) {
      state.motion = ActuationState::MOTION_UNKNOWN;
    } else if (stopped_) {
      state.motion = ActuationState::MOTION_STOPPED;
    } else {
      state.motion = holders_.empty() && !time_blocked ? ActuationState::MOTION_MOVING : ActuationState::MOTION_STOPPING;
    }
    state.drive_locked = !holders_.empty() || tampered_ || time_blocked;
    state.lock_holders.assign(holders_.begin(), holders_.end());
    if (tampered_) {state.lock_holders.push_back("tamper");}
    if (time_blocked) {state.lock_holders.push_back("time");}
    state.linear_speed_mps = static_cast<float>(linear_);
    state.angular_speed_radps = static_cast<float>(angular_);
    state.blocked_command_count = blocked_;
    state_pub_->publish(state);
  }

  std::string robot_id_;
  double input_timeout_, odom_timeout_, stop_linear_, stop_angular_, move_linear_, move_angular_, stop_hold_;
  double max_linear_, max_angular_;
  std::mutex mutex_;
  std::set<std::string> holders_;
  std::deque<std::pair<double, TwistStamped>> delayed_;
  double last_input_{0.0}, last_odom_{0.0}, below_since_{-1.0}, linear_{0.0}, angular_{0.0};
  bool stopped_{false}, passing_{false}, allow_fault_injection_{false}, tampered_{false};
  bool require_time_{true}, time_blocked_{false};
  double time_timeout_{3.0}, time_at_{-1e9};
  uint8_t time_state_{TimeValidity::STATE_UNKNOWN};
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Subscription<TimeValidity>::SharedPtr time_sub_;
  uint32_t blocked_{0};
  unsigned tick_{0}, check_tick_{0}, unknown_streak_{0};
  static constexpr unsigned UNKNOWN_CONFIRM_S = 3;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Publisher<TwistStamped>::SharedPtr out_pub_;
  rclcpp::Publisher<ActuationState>::SharedPtr state_pub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr in_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<SetDriveLock>::SharedPtr lock_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveGate>());
  rclcpp::shutdown();
  return 0;
}
