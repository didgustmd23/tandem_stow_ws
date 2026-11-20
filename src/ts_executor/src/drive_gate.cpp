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
//
// 이 프로젝트의 주행 명령 발행자(Nav2의 충돌 감시 출력, 정밀 정차 서버)는 모두 cmd_vel_request로 낸다.
// cmd_vel에 직접 쓰는 것은 이 노드뿐이다. 다만 사람이 cmd_vel에 직접 쓰는 것까지 막지는 못한다
// (차체 쪽 twist_mux가 표준 부품이라 그 안에 넣지 않았다).
#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <utility>
#include <set>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ts_interfaces/msg/actuation_state.hpp>
#include <ts_interfaces/srv/set_drive_lock.hpp>

using geometry_msgs::msg::TwistStamped;
using ts_interfaces::msg::ActuationState;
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
    declare_parameter<double>("inject_gain", 1.0);             // 나가는 명령에 곱한다(0.5 = 구동력이 절반)
    declare_parameter<double>("inject_delay_s", 0.0);          // 나가는 명령을 이만큼 늦춘다(s)

    out_pub_ = create_publisher<TwistStamped>("cmd_vel", 10);
    state_pub_ = create_publisher<ActuationState>("actuation_state", 10);
    in_sub_ = create_subscription<TwistStamped>(
      "cmd_vel_request", 10, [this](TwistStamped::ConstSharedPtr msg) {onRequest(*msg);});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "platform/odom/filtered", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdom(*msg);});
    lock_srv_ = create_service<SetDriveLock>(
      "set_drive_lock",
      [this](const std::shared_ptr<SetDriveLock::Request> req, std::shared_ptr<SetDriveLock::Response> res) {onLock(*req, *res);});
    // 시뮬레이션 시계가 아니라 벽시계로 돈다: 시뮬레이션 시계가 멈춰도 잠금과 상태 발행은 계속돼야 한다
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {onTimer();});
    RCLCPP_INFO(get_logger(), "최종 구동 게이트 시작 (%s): cmd_vel_request → cmd_vel", robot_id_.c_str());
  }

private:
  double nowSec() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}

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
    if (!holders_.empty()) {
      if (nonzero) {
        ++blocked_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "구동이 잠겨 있어 주행 명령을 차단한다 (누적 %u건, 잠금: %s)", blocked_,
          holders_.begin()->c_str());
      }
      return;                                  // 0은 타이머가 계속 내보낸다
    }
    TwistStamped out = msg;
    out.twist.linear.x = std::clamp(msg.twist.linear.x, -max_linear_, max_linear_);
    out.twist.angular.z = std::clamp(msg.twist.angular.z, -max_angular_, max_angular_);
    passing_ = true;
    // 시험용 고장 주입(제어 이상 탐지 평가용, 운용에서는 기본값 그대로): 구동력 저하와 응답 지연
    double gain = get_parameter("inject_gain").as_double();
    double delay = get_parameter("inject_delay_s").as_double();
    out.twist.linear.x *= gain;
    out.twist.angular.z *= gain;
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

  void onTimer()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    double now_s = nowSec();
    while (!delayed_.empty() && delayed_.front().first <= now_s) {
      if (holders_.empty()) {out_pub_->publish(delayed_.front().second);}   // 잠겼으면 밀린 명령도 버린다
      delayed_.pop_front();
    }
    if (!holders_.empty()) {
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
    if (!odom_fresh) {
      state.motion = ActuationState::MOTION_UNKNOWN;
    } else if (stopped_) {
      state.motion = ActuationState::MOTION_STOPPED;
    } else {
      state.motion = holders_.empty() ? ActuationState::MOTION_MOVING : ActuationState::MOTION_STOPPING;
    }
    state.drive_locked = !holders_.empty();
    state.lock_holders.assign(holders_.begin(), holders_.end());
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
  bool stopped_{false}, passing_{false};
  uint32_t blocked_{0};
  unsigned tick_{0};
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
