// 로컬 작업 실행기: 로봇 한 대가 제자리에서 하는 일(잠금, 조작, 적재 확인)을 맡는 액션 서버 (설계 A 계층, 7.1·7.8·9.3절).
//
//   작업 관리(D)  ──ExecuteLocalTask──▶  [이 노드]  ──ManipulateObject──▶  조작 서버(C)
//                                           │
//                                           └──SetDriveLock──▶  최종 구동 게이트
//
// 하는 일
//   - LOCK / UNLOCK: 인계 잠금. 잠근 뒤 "실제로 멈췄다"가 확인돼야 성공이다. 조작 로봇은 팔이 접힌 것이
//     확인된 경우에만 잠금을 푼다(팔을 뻗은 채 주행하지 않게).
//   - MANIPULATE(조작 로봇): 이 로봇이 잠겨 있고 실제로 멈췄으며, 상대 로봇도 그러하고 그 상태가 최신일 때만
//     조작 서버에 넘긴다. 실행 중에도 20 Hz로 같은 조건을 보다가 깨지면 조작을 취소시킨다.
//   - CONFIRM_LOAD(운송 로봇): 적재함의 한 자리가 기대한 상태(실렸다 / 비었다)인지 감지 광선으로 확인하고
//     그 자리에 물품을 등록하거나 해제한다.
//   - 적재 감시(운송 로봇): 등록한 물품이 이동 중에 자리에서 사라지면 LOST로 판정하고 스스로 구동을 잠근다(보호 잠금).
//
// 한 번에 하나만 실행한다. 실행 중에 온 Goal은 받아서 곧바로 REJECTED(BUSY)로 끝낸다.
// 배정·재배정은 하지 않는다(그건 D의 일이다). 주행 액션도 부르지 않는다.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <ts_interfaces/action/execute_local_task.hpp>
#include <ts_interfaces/action/manipulate_object.hpp>
#include <ts_interfaces/msg/actuation_state.hpp>
#include <ts_interfaces/msg/load_state.hpp>
#include <ts_interfaces/srv/set_drive_lock.hpp>

using ts_interfaces::action::ExecuteLocalTask;
using ts_interfaces::action::ManipulateObject;
using ts_interfaces::msg::ActuationState;
using ts_interfaces::msg::LoadState;
using ts_interfaces::srv::SetDriveLock;
using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteLocalTask>;
using ManipHandle = rclcpp_action::ClientGoalHandle<ManipulateObject>;
using Result = ExecuteLocalTask::Result;

namespace
{
const char * const HANDOVER = "handover";
const char * const PROTECTION_LOAD = "protection:load";
enum class Seen {INVALID, EMPTY, IN_AREA, OUT_OF_AREA};

double steadyNow()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class TaskExecutor : public rclcpp::Node
{
public:
  TaskExecutor() : Node("task_executor")
  {
    std::string ns = get_namespace();
    robot_id_ = declare_parameter<std::string>("robot_id", ns.empty() ? "" : ns.substr(1));
    role_ = declare_parameter<std::string>("role", "manipulator");            // manipulator 또는 transport
    state_timeout_ = declare_parameter<double>("state_timeout", 1.5);         // 구동 상태가 이보다 오래되면 쓰지 않는다(s)
    lock_timeout_ = declare_parameter<double>("lock_timeout", 10.0);          // 잠근 뒤 실제 정지를 기다리는 시간(s)
    // 적재 판정(개발 초깃값). 광선은 적재함 한쪽 테두리에서 반대쪽 테두리를 본다(robots/robot_2/tray.urdf.xacro).
    slot_count_ = declare_parameter<int>("slot_count", 3);
    empty_min_ = declare_parameter<double>("empty_min_range_m", 0.42);        // 이보다 멀면(반대쪽 테두리가 보이면) 비었다
    empty_max_ = declare_parameter<double>("empty_max_range_m", 0.49);        // 이보다 멀면 테두리도 안 보이는 것: 센서 이상
    stowed_range_ = declare_parameter<double>("stowed_range_m", 0.275);       // 제자리에 놓인 상자까지의 거리
    stowed_tolerance_ = declare_parameter<double>("stowed_tolerance_m", 0.05);  // 허용 영역: 위 거리 ± 이 값
    beam_timeout_ = declare_parameter<double>("beam_timeout", 1.0);
    confirm_hold_ = declare_parameter<double>("confirm_hold", 0.6);           // 확인 때 같은 관측이 이만큼 이어져야 한다(s)
    confirm_timeout_ = declare_parameter<double>("confirm_timeout", 5.0);
    // 순간적으로 어긋난 관측으로 바로 판정을 바꾸지 않는다: 이만큼 이어져야 LOST/UNKNOWN으로 바꾼다(s)
    lost_hold_ = declare_parameter<double>("lost_hold", 1.0);

    // 실행 중 매개변수 변경은 받지 않는다(바깥 프로세스가 판정 기준을 바꿀 수 있었다). 선언할 때는 막지 않는다
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (has_parameter(p.get_name())) {
            result.successful = false;
            result.reason = "실행기의 매개변수는 실행 중에 바꿀 수 없다: " + p.get_name();
          }
        }
        return result;
      });
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = group_;
    own_state_sub_ = create_subscription<ActuationState>(
      "actuation_state", 10, [this](ActuationState::ConstSharedPtr m) {onState(robot_id_, *m);}, opts);
    lock_client_ = create_client<SetDriveLock>("set_drive_lock", rclcpp::ServicesQoS(), group_);
    if (role_ == "manipulator") {
      manip_client_ = rclcpp_action::create_client<ManipulateObject>(this, "manipulate_object", group_);
    } else {
      slots_.resize(slot_count_);
      for (int i = 0; i < slot_count_; ++i) {
        beam_subs_.push_back(
          create_subscription<sensor_msgs::msg::LaserScan>(
            "sensors/load_beam_" + std::to_string(i) + "/scan", rclcpp::SensorDataQoS(),
            [this, i](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
              std::lock_guard<std::mutex> guard(mutex_);
              slots_[i].range = m->ranges.empty() ? std::numeric_limits<double>::quiet_NaN() : m->ranges[0];
              slots_[i].range_at = steadyNow();
            }, opts));
      }
      load_pub_ = create_publisher<LoadState>("load_state", 10);
      load_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {onLoadTimer();}, group_);
    }
    server_ = rclcpp_action::create_server<ExecuteLocalTask>(
      this, "execute_local_task",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteLocalTask::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> handle) {std::thread([this, handle]() {execute(handle);}).detach();},
      rcl_action_server_get_default_options(), group_);
    RCLCPP_INFO(get_logger(), "로컬 작업 실행기 시작 (%s, 역할 %s)", robot_id_.c_str(), role_.c_str());
  }

private:
  struct StateEntry {ActuationState msg; double at{0.0};};
  struct Slot
  {
    double range{std::numeric_limits<double>::quiet_NaN()}, range_at{0.0};
    bool registered{false}, lost{false};
    std::string object_id;
    double mismatch_since{-1.0};
    uint8_t state{LoadState::SLOT_UNKNOWN};
  };

  // ── 구동 상태 ─────────────────────────────────────────────────────────
  void onState(const std::string & robot, const ActuationState & msg)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    states_[robot] = StateEntry{msg, steadyNow()};
  }

  void watchPartner(const std::string & robot)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (partner_subs_.count(robot)) {return;}
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = group_;
    partner_subs_[robot] = create_subscription<ActuationState>(
      "/" + robot + "/actuation_state", 10, [this, robot](ActuationState::ConstSharedPtr m) {onState(robot, *m);}, opts);
  }

  // 구동 상태 토픽의 발행자가 그 로봇의 구동 게이트 하나뿐인가. DDS 보안이 없으면 누구든 거짓 "실제 정지 확인"을
  // 낼 수 있고, 그러면 상대 로봇이 움직이는데 팔을 적재함에 넣게 된다(docs/auth-design.md 9.3절). 그런 발행자가 보이면
  // 상태를 믿지 않는다. 노드 이름은 속일 수 있지만 게이트가 둘이 되면 그것도 걸린다.
  bool stateSourceOk(const std::string & robot, std::string & who)
  {
    const std::string ns = "/" + robot;
    int gates = 0;
    for (const auto & info : get_publishers_info_by_topic(ns + "/actuation_state")) {
      if (info.node_namespace() == ns && info.node_name() == "drive_gate") {
        ++gates;
        continue;
      }
      who = info.node_namespace() + "/" + info.node_name();
      return false;
    }
    if (gates != 1) {
      who = gates == 0 ? "구동 게이트 없음" : "구동 게이트가 둘 이상";
      return false;
    }
    return true;
  }

  // 그 로봇이 인계 잠금 상태로 실제 정지해 있고, 그 사실이 최신인가. 아니면 why에 이유와 오류 코드를 담는다.
  bool ready(const std::string & robot, std::string & why, uint16_t & code)
  {
    bool self = robot == robot_id_;
    std::string who;
    if (!stateSourceOk(robot, who)) {
      why = robot + "의 구동 상태에 예상하지 않은 발행자가 있어 믿을 수 없다(" + who + ")";
      code = self ? Result::ERROR_NOT_STOPPED : Result::ERROR_PARTNER_NOT_READY;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", why.c_str());
      return false;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    auto it = states_.find(robot);
    if (it == states_.end() || steadyNow() - it->second.at > state_timeout_) {
      why = robot + "의 구동 상태를 받지 못했거나 오래됐다";
      code = self ? Result::ERROR_NOT_STOPPED : Result::ERROR_PARTNER_NOT_READY;
      return false;
    }
    const ActuationState & s = it->second.msg;
    bool handover = std::find(s.lock_holders.begin(), s.lock_holders.end(), HANDOVER) != s.lock_holders.end();
    if (!handover) {
      why = robot + "의 구동이 인계 잠금 상태가 아니다";
      code = self ? Result::ERROR_NOT_LOCKED : Result::ERROR_PARTNER_NOT_READY;
      return false;
    }
    if (s.motion != ActuationState::MOTION_STOPPED) {
      why = robot + "의 실제 정지가 확인되지 않는다";
      code = self ? Result::ERROR_NOT_STOPPED : Result::ERROR_PARTNER_NOT_READY;
      return false;
    }
    return true;
  }

  bool setLock(const std::string & holder, bool locked)
  {
    if (!lock_client_->wait_for_service(std::chrono::seconds(3))) {return false;}
    auto req = std::make_shared<SetDriveLock::Request>();
    req->holder = holder;
    req->locked = locked;
    auto future = lock_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {return false;}
    return future.get()->accepted;
  }

  // ── Goal 실행 ─────────────────────────────────────────────────────────
  void finish(const std::shared_ptr<GoalHandle> & handle, std::shared_ptr<Result> result, uint8_t status, uint16_t code,
    const std::string & message)
  {
    result->status = status;
    result->error_code = code;
    result->message = message;
    const auto & goal = *handle->get_goal();
    if (status == Result::STATUS_SUCCEEDED) {
      RCLCPP_INFO(get_logger(), "[%s] %s 끝: %s", goal.task_id.c_str(), kindName(goal.kind), message.c_str());
      handle->succeed(result);
    } else if (status == Result::STATUS_CANCELED) {
      RCLCPP_WARN(get_logger(), "[%s] %s 취소됨: %s", goal.task_id.c_str(), kindName(goal.kind), message.c_str());
      handle->canceled(result);
    } else {
      RCLCPP_WARN(
        get_logger(), "[%s] %s %s: %s", goal.task_id.c_str(), kindName(goal.kind),
        status == Result::STATUS_REJECTED ? "거절" : "실패", message.c_str());
      handle->abort(result);
    }
  }

  static const char * kindName(uint8_t kind)
  {
    switch (kind) {
      case ExecuteLocalTask::Goal::KIND_LOCK: return "LOCK";
      case ExecuteLocalTask::Goal::KIND_UNLOCK: return "UNLOCK";
      case ExecuteLocalTask::Goal::KIND_MANIPULATE: return "MANIPULATE";
      case ExecuteLocalTask::Goal::KIND_CONFIRM_LOAD: return "CONFIRM_LOAD";
      default: return "?";
    }
  }

  void feedback(const std::shared_ptr<GoalHandle> & handle, const std::string & phase, float ratio)
  {
    auto fb = std::make_shared<ExecuteLocalTask::Feedback>();
    fb->phase = phase;
    fb->progress_ratio = ratio;
    handle->publish_feedback(fb);
  }

  void execute(const std::shared_ptr<GoalHandle> handle)
  {
    auto result = std::make_shared<Result>();
    const auto goal = handle->get_goal();
    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_BUSY, "다른 로컬 작업을 실행 중이다");
      return;
    }
    switch (goal->kind) {
      case ExecuteLocalTask::Goal::KIND_LOCK: doLock(handle, result); break;
      case ExecuteLocalTask::Goal::KIND_UNLOCK: doUnlock(handle, result); break;
      case ExecuteLocalTask::Goal::KIND_MANIPULATE: doManipulate(handle, result); break;
      case ExecuteLocalTask::Goal::KIND_CONFIRM_LOAD: doConfirmLoad(handle, result); break;
      default: finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_BAD_GOAL, "알 수 없는 작업 종류");
    }
    busy_ = false;
  }

  void doLock(const std::shared_ptr<GoalHandle> & handle, std::shared_ptr<Result> result)
  {
    feedback(handle, "LOCK", 0.0f);
    if (!setLock(HANDOVER, true)) {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_UNAVAILABLE, "구동 게이트가 응답하지 않는다");
      return;
    }
    // 잠금 요청과 실제 정지 확인은 별개다: 게이트가 STOPPED를 낼 때까지 기다린다
    std::string why;
    uint16_t code = Result::ERROR_NOT_STOPPED;
    double end = steadyNow() + lock_timeout_;
    while (rclcpp::ok() && steadyNow() < end) {
      if (ready(robot_id_, why, code)) {
        finish(handle, result, Result::STATUS_SUCCEEDED, Result::ERROR_NONE, "구동을 잠갔고 실제 정지를 확인했다");
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    // 정지를 확인하지 못했다. 잠금은 풀지 않는다(안전한 쪽)
    finish(handle, result, Result::STATUS_FAILED, code, why + " (잠금은 걸린 채로 둔다)");
  }

  void doUnlock(const std::shared_ptr<GoalHandle> & handle, std::shared_ptr<Result> result)
  {
    feedback(handle, "UNLOCK", 0.0f);
    if (role_ == "manipulator" && !arm_stowed_) {
      finish(
        handle, result, Result::STATUS_REJECTED, Result::ERROR_ARM_NOT_STOWED,
        "팔이 접힌 것이 확인되지 않아 인계 잠금을 풀지 않는다");
      return;
    }
    if (!setLock(HANDOVER, false)) {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_UNAVAILABLE, "구동 게이트가 응답하지 않는다");
      return;
    }
    finish(handle, result, Result::STATUS_SUCCEEDED, Result::ERROR_NONE, "인계 잠금을 풀었다");
  }

  void doManipulate(const std::shared_ptr<GoalHandle> & handle, std::shared_ptr<Result> result)
  {
    const auto goal = handle->get_goal();
    result->tool_holding = ManipulateObject::Result::HOLDING_UNKNOWN;
    if (role_ != "manipulator") {
      finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_BAD_GOAL, "이 로봇에는 팔이 없다");
      return;
    }
    // 시작 조건: 이 로봇과 상대 로봇이 인계 잠금 상태로 실제 정지해 있어야 한다
    std::string why;
    uint16_t code = Result::ERROR_NONE;
    if (!goal->partner_robot_id.empty()) {watchPartner(goal->partner_robot_id);}
    bool ok = false;
    double end = steadyNow() + 2.0;            // 상대 상태 구독을 방금 만들었을 수 있어 잠깐 기다려 본다
    while (rclcpp::ok() && steadyNow() < end) {
      ok = ready(robot_id_, why, code) && (goal->partner_robot_id.empty() || ready(goal->partner_robot_id, why, code));
      if (ok) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!ok) {
      finish(handle, result, Result::STATUS_REJECTED, code, why + " — 조작을 시작하지 않았다");
      return;
    }
    if (!manip_client_->wait_for_action_server(std::chrono::seconds(10))) {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_UNAVAILABLE, "조작 서버가 없다");
      return;
    }
    ManipulateObject::Goal mg;
    mg.task_id = goal->task_id;
    mg.object_id = goal->object_id;
    mg.operation = goal->operation;
    mg.target_pose = goal->target_pose;
    mg.use_perception = goal->use_perception;
    mg.container_pose = goal->container_pose;
    mg.approach_height_m = goal->approach_height_m;
    // 집기 후보 선호: 해석하지 않고 그대로 넘긴다(쓸지는 조작 서버가 다시 확인하고 정한다)
    mg.has_candidate_preference = goal->has_candidate_preference;
    mg.preferred_candidate_id = goal->preferred_candidate_id;
    mg.candidate_set_id = goal->candidate_set_id;
    mg.candidate_proposal_id = goal->candidate_proposal_id;
    mg.candidate_scene_revision = goal->candidate_scene_revision;
    rclcpp_action::Client<ManipulateObject>::SendGoalOptions options;
    options.feedback_callback =
      [this, handle](ManipHandle::SharedPtr, const std::shared_ptr<const ManipulateObject::Feedback> fb) {
        feedback(handle, fb->phase, fb->progress_ratio);
      };
    auto sent = manip_client_->async_send_goal(mg, options);
    if (sent.wait_for(std::chrono::seconds(20)) != std::future_status::ready || !sent.get()) {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_UNAVAILABLE, "조작 서버가 Goal을 받지 않았다");
      return;
    }
    auto manip = sent.get();
    arm_stowed_ = false;                       // 지금부터 팔이 움직인다
    auto done = manip_client_->async_get_result(manip);

    // 실행 중 감시: 조건이 깨지거나 취소 요청이 오면 조작을 취소시키고 그 결과를 기다린다
    bool tripped = false, canceled = false;
    while (rclcpp::ok() && done.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      if (tripped || canceled) {continue;}
      if (handle->is_canceling()) {
        canceled = true;
        manip_client_->async_cancel_goal(manip);
      } else if (!ready(robot_id_, why, code) ||
        (!goal->partner_robot_id.empty() && !ready(goal->partner_robot_id, why, code)))
      {
        tripped = true;
        RCLCPP_ERROR(get_logger(), "[%s] 실행 조건이 깨졌다: %s — 조작을 중단시킨다", goal->task_id.c_str(), why.c_str());
        manip_client_->async_cancel_goal(manip);
      }
    }
    if (!rclcpp::ok()) {return;}
    auto wrapped = done.get();
    const auto & mr = *wrapped.result;
    result->manipulation_status = mr.status;
    result->manipulation_error_code = mr.error_code;
    result->tool_holding = mr.tool_holding;
    result->failed_phase = mr.failed_phase;
    result->object_pose = mr.object_pose;
    result->container_pose = mr.container_pose;
    result->grasp_candidate = mr.grasp_candidate;
    result->grasp_yaw_rad = mr.grasp_yaw_rad;
    bool succeeded = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && mr.status == ManipulateObject::Result::STATUS_SUCCEEDED;
    if (tripped) {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_INTERLOCK_TRIPPED, why + " — 조작을 중단시켰다");
    } else if (canceled) {
      finish(handle, result, Result::STATUS_CANCELED, Result::ERROR_NONE, "취소 요청으로 조작을 중단시켰다");
    } else if (succeeded) {
      // 놓기와 팔 접기는 팔을 접은 자세로 끝난다
      arm_stowed_ = goal->operation == ManipulateObject::Goal::OPERATION_PLACE ||
        goal->operation == ManipulateObject::Goal::OPERATION_STOW;
      finish(handle, result, Result::STATUS_SUCCEEDED, Result::ERROR_NONE, mr.message);
    } else {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_MANIPULATION, mr.message);
    }
  }

  // ── 적재 판정(운송 로봇) ──────────────────────────────────────────────
  Seen seen(const Slot & slot, double now) const
  {
    if (slot.range_at <= 0.0 || now - slot.range_at > beam_timeout_ || std::isnan(slot.range)) {return Seen::INVALID;}
    if (slot.range > empty_max_) {return Seen::INVALID;}      // 반대쪽 테두리도 안 보인다(무한대 포함)
    if (slot.range >= empty_min_) {return Seen::EMPTY;}
    return std::abs(slot.range - stowed_range_) <= stowed_tolerance_ ? Seen::IN_AREA : Seen::OUT_OF_AREA;
  }

  bool handoverLocked()                        // mutex_를 쥔 채 부른다
  {
    auto it = states_.find(robot_id_);
    if (it == states_.end()) {return false;}
    const auto & holders = it->second.msg.lock_holders;
    return std::find(holders.begin(), holders.end(), HANDOVER) != holders.end();
  }

  void onLoadTimer()
  {
    LoadState msg;
    bool lost_now = false;
    std::string lost_what;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      double now = steadyNow();
      bool handover = handoverLocked();
      for (size_t i = 0; i < slots_.size(); ++i) {
        Slot & s = slots_[i];
        Seen v = seen(s, now);
        if (!s.registered) {
          // 등록하지 않은 자리: 비어 보이면 EMPTY, 무언가 있거나 센서가 이상하면 UNKNOWN
          s.state = v == Seen::EMPTY ? LoadState::SLOT_EMPTY : LoadState::SLOT_UNKNOWN;
          s.mismatch_since = -1.0;
        } else if (s.lost) {
          s.state = LoadState::SLOT_LOST;
        } else if (v == Seen::IN_AREA) {
          s.state = LoadState::SLOT_STOWED;
          s.mismatch_since = -1.0;
        } else {
          if (s.mismatch_since < 0.0) {s.mismatch_since = now;}
          if (now - s.mismatch_since >= lost_hold_) {
            // 인계 중(잠겨 있음)에는 팔이 물품을 꺼내는 것이 정상이므로 LOST로 보지 않는다. 확인 절차가 정리한다.
            if (v == Seen::EMPTY && !handover) {
              s.lost = true;
              s.state = LoadState::SLOT_LOST;
              lost_now = true;
              lost_what = "자리 " + std::to_string(i) + "의 " + s.object_id;
            } else {
              s.state = LoadState::SLOT_UNKNOWN;
            }
          }
        }
        msg.slot_states.push_back(s.state);
        msg.slot_object_ids.push_back(s.object_id);
        msg.slot_range_m.push_back(static_cast<float>(s.range));
      }
    }
    msg.stamp = now();
    msg.robot_id = robot_id_;
    load_pub_->publish(msg);
    if (lost_now) {
      RCLCPP_ERROR(get_logger(), "적재 이상: 이동 중 %s가 사라졌다 — 구동을 보호 잠금한다", lost_what.c_str());
      auto req = std::make_shared<SetDriveLock::Request>();
      req->holder = PROTECTION_LOAD;
      req->locked = true;
      lock_client_->async_send_request(req, [](rclcpp::Client<SetDriveLock>::SharedFuture) {});
    }
  }

  void doConfirmLoad(const std::shared_ptr<GoalHandle> & handle, std::shared_ptr<Result> result)
  {
    const auto goal = handle->get_goal();
    result->load_state = LoadState::SLOT_UNKNOWN;
    bool want_stowed = goal->expected_load_state == LoadState::SLOT_STOWED;
    if (role_ != "transport" || goal->slot_index >= slots_.size() ||
      (!want_stowed && goal->expected_load_state != LoadState::SLOT_EMPTY))
    {
      finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_BAD_GOAL, "적재 확인을 할 수 없는 Goal이다");
      return;
    }
    feedback(handle, "CONFIRM_LOAD", 0.0f);
    Seen want = want_stowed ? Seen::IN_AREA : Seen::EMPTY;
    double end = steadyNow() + confirm_timeout_, since = -1.0, range = 0.0;
    Seen last = Seen::INVALID;
    while (rclcpp::ok() && steadyNow() < end) {
      double now = steadyNow();
      {
        std::lock_guard<std::mutex> guard(mutex_);
        last = seen(slots_[goal->slot_index], now);
        range = slots_[goal->slot_index].range;
      }
      if (last != want) {
        since = -1.0;
      } else {
        if (since < 0.0) {since = now;}
        if (now - since >= confirm_hold_) {
          {
            std::lock_guard<std::mutex> guard(mutex_);
            Slot & s = slots_[goal->slot_index];
            s.registered = want_stowed;
            s.object_id = want_stowed ? goal->object_id : "";
            s.lost = false;
            s.mismatch_since = -1.0;
            s.state = want_stowed ? LoadState::SLOT_STOWED : LoadState::SLOT_EMPTY;
            result->load_state = s.state;
          }
          char text[160];
          snprintf(
            text, sizeof(text), "자리 %u: %s (광선 거리 %.3f m)", goal->slot_index,
            want_stowed ? "허용 영역 안에 실렸다" : "비었다", range);
          finish(handle, result, Result::STATUS_SUCCEEDED, Result::ERROR_NONE, text);
          return;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    const char * saw = last == Seen::EMPTY ? "비어 있다" : last == Seen::IN_AREA ? "물체가 제자리에 있다" :
      last == Seen::OUT_OF_AREA ? "물체가 허용 영역 밖에 있다" : "센서 값이 유효하지 않다";
    char text[200];
    snprintf(
      text, sizeof(text), "자리 %u가 기대(%s)와 다르다: %s (광선 거리 %.3f m)", goal->slot_index,
      want_stowed ? "실림" : "비었음", saw, range);
    finish(handle, result, Result::STATUS_FAILED, Result::ERROR_LOAD_MISMATCH, text);
  }

  std::string robot_id_, role_;
  double state_timeout_, lock_timeout_, empty_min_, empty_max_, stowed_range_, stowed_tolerance_;
  double beam_timeout_, confirm_hold_, confirm_timeout_, lost_hold_;
  int slot_count_;
  std::mutex mutex_;
  std::map<std::string, StateEntry> states_;
  std::vector<Slot> slots_;
  std::atomic<bool> busy_{false}, arm_stowed_{true};   // 시작할 때 팔은 접혀 있다고 본다(기동 절차가 접어 둔다)
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<ActuationState>::SharedPtr own_state_sub_;
  std::map<std::string, rclcpp::Subscription<ActuationState>::SharedPtr> partner_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> beam_subs_;
  rclcpp::Client<SetDriveLock>::SharedPtr lock_client_;
  rclcpp_action::Client<ManipulateObject>::SharedPtr manip_client_;
  rclcpp_action::Server<ExecuteLocalTask>::SharedPtr server_;
  rclcpp::Publisher<LoadState>::SharedPtr load_pub_;
  rclcpp::TimerBase::SharedPtr load_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TaskExecutor>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 6);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
