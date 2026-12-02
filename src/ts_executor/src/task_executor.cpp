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
//
// 실행 원장과 권한(설계 7.9·7.11절, 계약 5.1~5.3절)
//   - 실행 원장: 받은 Goal의 execution_id를 실행 전에 파일에 남긴다. 같은 ID가 다시 오면 다시 실행하지 않는다
//     (끝났으면 기록된 결과를 돌려주고, 실행 중이거나 인자가 다르면 DUPLICATE_REQUEST로 거절한다). 다시 떴을 때
//     끝나지 않았던 실행은 UNCERTAIN으로 둔다. 작업 관리는 /<robot>/executor/query로 실행 ID의 결과를 묻는다
//   - 배정 유효성: 물리 동작 전에 작업 관리(/fleet/assignment_check)에 묻는다. 권한의 기한은 요청을 보낸 시각
//     + 응답의 validity_s다(응답 받은 시각으로 늘리지 않는다). 조작 중에는 주기적으로 다시 묻고, 무효·무응답으로
//     기한이 지나거나 작업 관리 세션이 바뀌면(다시 떴다) lease를 철회하고 조작을 취소한다
//   - 조작 lease: 조작 서버가 첫 물리 동작 전에 받고 실행 중 갱신한다(/<robot>/executor/lease). 기한은 상한과 남은
//     작업 관리 권한 중 짧은 쪽이다. 철회는 /<robot>/executor/lease/revoke로 알리고 조작 취소를 함께 보낸다
//   - require_assignment:=false(시험 하네스가 작업 관리 없이 실행기를 직접 부를 때만)면 배정 확인을 하지 않는다
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <future>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <ts_interfaces/action/execute_local_task.hpp>
#include <ts_interfaces/action/manipulate_object.hpp>
#include <ts_interfaces/msg/actuation_state.hpp>
#include <ts_interfaces/msg/execution_lease_revoke.hpp>
#include <ts_interfaces/msg/time_validity.hpp>
#include <ts_interfaces/msg/load_state.hpp>
#include <ts_interfaces/srv/check_assignment.hpp>
#include <ts_interfaces/srv/execution_lease.hpp>
#include <ts_interfaces/srv/query_execution.hpp>
#include <ts_interfaces/srv/set_drive_lock.hpp>

using ts_interfaces::action::ExecuteLocalTask;
using ts_interfaces::action::ManipulateObject;
using ts_interfaces::msg::ActuationState;
using ts_interfaces::msg::ExecutionLeaseRevoke;
using ts_interfaces::msg::TimeValidity;
using ts_interfaces::msg::LoadState;
using ts_interfaces::srv::CheckAssignment;
using ts_interfaces::srv::ExecutionLease;
using ts_interfaces::srv::QueryExecution;
using ts_interfaces::srv::SetDriveLock;
using json = nlohmann::json;
using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteLocalTask>;
using ManipHandle = rclcpp_action::ClientGoalHandle<ManipulateObject>;
using Result = ExecuteLocalTask::Result;

namespace
{
const char * const HANDOVER = "handover";
const char * const PROTECTION_LOAD = "protection:load";
enum class Seen {INVALID, EMPTY, IN_AREA, OUT_OF_AREA};

// 감독용 단조 시계(CLOCK_BOOTTIME): 절전 시간도 센다(설계 6절). 이름은 예전 그대로 둔다
double steadyNow()
{
  timespec ts{};
  clock_gettime(CLOCK_BOOTTIME, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

std::string randomHex(size_t n)
{
  static thread_local std::mt19937_64 gen(std::random_device{}());
  static const char * digits = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; ++i) {s += digits[gen() % 16];}
  return s;
}

template<typename UUID>
std::string uuidHex(const UUID & uuid)
{
  char buf[3];
  std::string s;
  for (auto b : uuid) {
    snprintf(buf, sizeof(buf), "%02x", static_cast<unsigned>(b));
    s += buf;
  }
  return s;
}

bool terminalState(const std::string & s)
{
  return s == "SUCCEEDED" || s == "FAILED" || s == "REJECTED" || s == "CANCELED" || s == "UNCERTAIN";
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
    // 실행 원장과 권한(위 설명). 시작할 때만 읽는다
    require_assignment_ = declare_parameter<bool>("require_assignment", true);
    assignment_period_ = declare_parameter<double>("assignment_period", 1.0);   // 조작 중 배정 확인 주기(s)
    lease_cap_ = declare_parameter<double>("lease_cap", 2.0);                   // lease 한 번의 상한(s)
    // 시간 유효성(설계 7.6절 "A 실행 계층은 만료·이상 상태에서 새 실행 권한을 제한한다"): /fleet/time_validity가 VALID가
    // 아니거나 time_validity_timeout초 넘게 끊기면 새 조작·잠금 해제와 첫 lease를 주지 않는다. 진행 중 조작의 lease 갱신은
    // 막지 않는다(조작 서버는 단계 사이에서만 멈춘다). 잠금 걸기와 적재 확인은 안전을 높이거나 관측뿐이라 받는다
    require_time_ = declare_parameter<bool>("require_time_validity", true);
    time_timeout_ = declare_parameter<double>("time_validity_timeout", 3.0);
    {
      const char * ws = std::getenv("TS_WS");
      std::string def = std::string(ws ? ws : ".") + "/log/executor_" + robot_id_ + "_ledger.json";
      ledger_path_ = declare_parameter<std::string>("ledger", def);
    }
    a_session_ = randomHex(12);
    loadLedger();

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
    time_sub_ = create_subscription<TimeValidity>(
      "/fleet/time_validity", 10, [this](TimeValidity::ConstSharedPtr m) {
        std::lock_guard<std::mutex> guard(mutex_);
        time_state_ = m->state;
        time_detail_ = m->detail;
        time_at_ = steadyNow();
      }, opts);
    own_state_sub_ = create_subscription<ActuationState>(
      "actuation_state", 10, [this](ActuationState::ConstSharedPtr m) {onState(robot_id_, *m);}, opts);
    lock_client_ = create_client<SetDriveLock>("set_drive_lock", rclcpp::ServicesQoS(), group_);
    assign_client_ = create_client<CheckAssignment>("/fleet/assignment_check", rclcpp::ServicesQoS(), group_);
    query_srv_ = create_service<QueryExecution>(
      "executor/query",
      [this](const std::shared_ptr<QueryExecution::Request> req, std::shared_ptr<QueryExecution::Response> res) {
        onQuery(*req, *res);
      }, rclcpp::ServicesQoS(), group_);
    if (role_ == "manipulator") {
      manip_client_ = rclcpp_action::create_client<ManipulateObject>(this, "manipulate_object", group_);
      lease_srv_ = create_service<ExecutionLease>(
        "executor/lease",
        [this](const std::shared_ptr<ExecutionLease::Request> req, std::shared_ptr<ExecutionLease::Response> res) {
          onLease(*req, *res);
        }, rclcpp::ServicesQoS(), group_);
      revoke_pub_ = create_publisher<ExecutionLeaseRevoke>("executor/lease/revoke", rclcpp::QoS(10).reliable());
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
    RCLCPP_INFO(
      get_logger(), "로컬 작업 실행기 시작 (%s, 역할 %s, 세션 %s, 배정 확인 %s, 원장 %s)", robot_id_.c_str(), role_.c_str(),
      a_session_.c_str(), require_assignment_ ? "켬" : "끔(시험 하네스)", ledger_path_.c_str());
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
  // 실행 원장의 한 줄: 실행 ID 하나의 상태와 결과
  struct Rec
  {
    std::string state, digest, task_id, kind, message;
    uint8_t status{0}, manip_status{0}, holding{0}, load_state{0};
    uint16_t error_code{0}, manip_error{0};
  };
  // 지금 조작 서버에 맡긴 조작 하나와 그 lease
  struct ActiveManip
  {
    std::string execution_id, goal_id;
    uint32_t generation{0};
    double lease_deadline{0.0};               // 실행기 쪽 기한: 발급 시각 + lease_s
    bool revoked{false};
  };

  // ── 실행 원장 ─────────────────────────────────────────────────────────
  void loadLedger()
  {
    std::ifstream in(ledger_path_);
    if (!in) {return;}
    try {
      json j = json::parse(in);
      size_t uncertain = 0;
      for (auto & [id, v] : j.at("records").items()) {
        Rec r;
        r.state = v.value("state", "UNCERTAIN");
        r.digest = v.value("digest", "");
        r.task_id = v.value("task_id", "");
        r.kind = v.value("kind", "");
        r.message = v.value("message", "");
        r.status = v.value("status", 0);
        r.error_code = v.value("error_code", 0);
        r.manip_status = v.value("manip_status", 0);
        r.manip_error = v.value("manip_error", 0);
        r.holding = v.value("holding", 0);
        r.load_state = v.value("load_state", 0);
        if (!terminalState(r.state)) {       // 실행 도중 다시 떴다: 물리 동작이 있었을 수 있다
          r.state = "UNCERTAIN";
          r.error_code = Result::ERROR_UNCERTAIN;
          r.message = "실행기가 실행 도중 다시 떴다: 결과를 확정할 수 없다";
          ++uncertain;
        }
        recs_[id] = r;
      }
      RCLCPP_INFO(get_logger(), "실행 원장을 읽었다: %zu건(결과를 모르는 것 %zu건)", recs_.size(), uncertain);
      if (uncertain) {saveLedger();}
    } catch (const std::exception & e) {
      // 원장을 믿을 수 없으면 뜨지 않는다(같은 실행을 다시 하게 될 수 있다)
      RCLCPP_FATAL(get_logger(), "실행 원장 %s를 읽을 수 없다: %s", ledger_path_.c_str(), e.what());
      throw;
    }
  }

  bool saveLedger()                            // ledger_mutex_를 쥔 채 부른다
  {
    json j;
    j["a_session"] = a_session_;
    j["records"] = json::object();
    for (const auto & [id, r] : recs_) {
      j["records"][id] = {{"state", r.state}, {"digest", r.digest}, {"task_id", r.task_id}, {"kind", r.kind},
        {"message", r.message}, {"status", r.status}, {"error_code", r.error_code}, {"manip_status", r.manip_status},
        {"manip_error", r.manip_error}, {"holding", r.holding}, {"load_state", r.load_state}};
    }
    const std::string tmp = ledger_path_ + ".tmp", text = j.dump();
    FILE * f = std::fopen(tmp.c_str(), "w");
    if (!f) {return false;}
    bool ok = std::fwrite(text.data(), 1, text.size(), f) == text.size() && std::fflush(f) == 0 && ::fsync(fileno(f)) == 0;
    std::fclose(f);
    return ok && std::rename(tmp.c_str(), ledger_path_.c_str()) == 0;
  }

  static std::string digestOf(const ExecuteLocalTask::Goal & g)
  {
    std::ostringstream s;
    s << static_cast<int>(g.kind) << '|' << g.task_id << '|' << g.object_id << '|' << g.transfer_id << '|' <<
      g.assignment_generation << '|' << g.partner_robot_id << '|' << static_cast<int>(g.operation) << '|' <<
      g.slot_index << '|' << static_cast<int>(g.expected_load_state) << '|' << g.use_perception << '|' <<
      g.target_pose.pose.position.x << ',' << g.target_pose.pose.position.y << ',' << g.target_pose.pose.position.z;
    return s.str();
  }

  // 결과를 원장에 남긴다(execution_id가 있는 Goal만)
  void recordResult(const ExecuteLocalTask::Goal & goal, const Result & r, const std::string & state)
  {
    if (goal.execution_id.empty()) {return;}
    std::lock_guard<std::mutex> guard(ledger_mutex_);
    Rec & rec = recs_[goal.execution_id];
    rec.state = state;
    rec.status = r.status;
    rec.error_code = r.error_code;
    rec.message = r.message;
    rec.manip_status = r.manipulation_status;
    rec.manip_error = r.manipulation_error_code;
    rec.holding = r.tool_holding;
    rec.load_state = r.load_state;
    if (!saveLedger()) {RCLCPP_ERROR(get_logger(), "실행 원장을 쓰지 못했다(%s)", ledger_path_.c_str());}
  }

  void onQuery(const QueryExecution::Request & req, QueryExecution::Response & res)
  {
    // 조작 능력은 실행 ID와 상관없이 답한다(작업 관리가 예비 조작 로봇을 고를 때 본다)
    res.manipulation_ready = manip_client_ && manip_client_->action_server_is_ready();
    res.arm_stowed = role_ == "manipulator" && arm_stowed_;
    std::lock_guard<std::mutex> guard(ledger_mutex_);
    auto it = recs_.find(req.execution_id);
    res.known = it != recs_.end();
    if (!res.known) {return;}
    const Rec & r = it->second;
    res.state = r.state;
    res.status = r.status;
    res.error_code = r.error_code;
    res.manipulation_status = r.manip_status;
    res.manipulation_error_code = r.manip_error;
    res.tool_holding = r.holding;
    res.load_state = r.load_state;
    res.message = r.message;
  }

  // ── 배정 유효성(작업 관리) ─────────────────────────────────────────────
  // 작업 관리에 묻는다. 유효하면 권한 기한(요청 시각 + validity_s)을 늘리고 true. 세션이 바뀌었으면(작업 관리가
  // 다시 떴다) 무효로 본다(first면 세션을 새로 기록한다).
  bool checkAssignment(const ExecuteLocalTask::Goal & goal, bool first, std::string & why)
  {
    if (!require_assignment_) {
      std::lock_guard<std::mutex> guard(auth_mutex_);
      auth_deadline_ = steadyNow() + 1e9;
      return true;
    }
    if (!assign_client_->service_is_ready()) {
      why = "작업 관리의 배정 확인 서비스가 없다";
      return false;
    }
    auto req = std::make_shared<CheckAssignment::Request>();
    req->request_id = a_session_ + "-" + std::to_string(++assign_seq_);
    req->a_session_id = a_session_;
    req->robot_id = robot_id_;
    req->execution_id = goal.execution_id;
    req->task_id = goal.task_id;
    req->assignment_generation = goal.assignment_generation;
    const double t_a = steadyNow();
    auto future = assign_client_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(1000)) != std::future_status::ready) {
      assign_client_->remove_pending_request(future);
      why = "작업 관리가 배정 확인에 응답하지 않았다";
      return false;
    }
    auto res = future.get();
    std::lock_guard<std::mutex> guard(auth_mutex_);
    if (first) {
      d_session_ = res->d_session_id;
    } else if (res->d_session_id != d_session_) {
      why = "작업 관리 세션이 바뀌었다(작업 관리가 다시 떴다)";
      return false;
    }
    if (!res->valid) {
      why = "작업 관리가 배정을 확인하지 않았다: " + res->reason;
      return false;
    }
    auth_deadline_ = std::max(first ? 0.0 : auth_deadline_, t_a + res->validity_s);
    return true;
  }

  double authorityLeft()
  {
    std::lock_guard<std::mutex> guard(auth_mutex_);
    return auth_deadline_ - steadyNow();
  }

  // 시간이 무효인 이유(유효하면 빈 문자열)
  std::string timeInvalid()
  {
    if (!require_time_) {return "";}
    std::lock_guard<std::mutex> guard(mutex_);
    const double age = steadyNow() - time_at_;
    if (time_at_ < 0.0) {return "시간 유효성을 받지 못했다(시계 감시 없음)";}
    if (age > time_timeout_) {return "시간 유효성이 " + std::to_string(static_cast<int>(age)) + "초 끊겼다";}
    if (time_state_ != TimeValidity::STATE_VALID) {
      return "시간 유효성 무효(상태 " + std::to_string(time_state_) + ": " + time_detail_ + ")";
    }
    return "";
  }

  // ── 조작 lease(조작 서버) ──────────────────────────────────────────────
  void onLease(const ExecutionLease::Request & req, ExecutionLease::Response & res)
  {
    std::lock_guard<std::mutex> guard(lease_mutex_);
    auto cached = lease_cache_.find(req.request_id);
    if (cached != lease_cache_.end()) {res = cached->second; return;}   // 같은 요청의 재전송: 같은 응답
    res.granted = false;
    const double now = steadyNow(), left = authorityLeft();
    if (!active_ || active_->execution_id != req.execution_id) {
      res.reason = "NO_ACTIVE_GOAL";
    } else if (active_->goal_id.empty() && req.kind != ExecutionLease::Request::KIND_FIRST) {
      res.reason = "GOAL_MISMATCH";
    } else if (!active_->goal_id.empty() && active_->goal_id != req.goal_id) {
      res.reason = "GOAL_MISMATCH";
    } else if (left <= 0.0) {
      res.reason = "ASSIGNMENT_INVALID";
    } else if (req.kind == ExecutionLease::Request::KIND_FIRST && !timeInvalid().empty()) {
      res.reason = "TIME_INVALID";                       // 새 실행 권한을 주지 않는다(설계 7.6절)
    } else if (req.kind == ExecutionLease::Request::KIND_FIRST) {
      if (active_->generation > 0) {
        // 이미 이 Goal에 lease를 준 적이 있다(응답 유실 뒤 재동기화). 그 세대로 물리 동작이 나갔는지 확인할 수단이
        // 없다(명령 확인 기록이 없다): 이전 세대를 막고 확정할 수 없다고 답한다
        active_->revoked = true;
        res.reason = "LEASE_RESYNC_UNCERTAIN";
      } else {
        // 수락 응답보다 lease 요청이 먼저 올 수 있다(조작 서버는 받자마자 요청한다). 그때는 이 실행의 Goal UUID를
        // 여기서 묶고, 수락 응답이 오면 같은지 확인한다(다르면 철회)
        if (active_->goal_id.empty()) {active_->goal_id = req.goal_id;}
        active_->generation = 1;
        res.granted = true;
      }
    } else if (req.kind == ExecutionLease::Request::KIND_RENEW) {
      if (active_->revoked) {
        res.reason = "LEASE_REVOKED";
      } else if (req.lease_generation != active_->generation || now > active_->lease_deadline) {
        res.reason = "LEASE_EXPIRED";
      } else {
        res.granted = true;
      }
    } else {
      res.reason = "BAD_KIND";
    }
    if (res.granted) {
      const float lease_s = static_cast<float>(std::min(lease_cap_, left));
      active_->lease_deadline = now + lease_s;
      res.lease_generation = active_->generation;
      res.lease_s = lease_s;
    }
    lease_cache_[req.request_id] = res;
    if (lease_cache_.size() > 2000) {lease_cache_.erase(lease_cache_.begin());}
  }

  void revokeLease(const std::string & reason)
  {
    std::lock_guard<std::mutex> guard(lease_mutex_);
    if (!active_ || active_->revoked) {return;}
    active_->revoked = true;
    ExecutionLeaseRevoke msg;
    msg.execution_id = active_->execution_id;
    msg.goal_id = active_->goal_id;
    msg.lease_generation = active_->generation;
    msg.reason = reason;
    revoke_pub_->publish(msg);
    RCLCPP_ERROR(get_logger(), "[%s] lease 철회: %s", active_->execution_id.c_str(), reason.c_str());
  }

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

  // 시간 무효 중의 조건 판정: 받은 구동 상태가 분명히 조건을 어기는가(인계 잠금이 풀렸거나 움직이고 있다).
  // 상태가 오래됐거나 정지 여부가 UNKNOWN인 것은 어긴 것으로 보지 않는다(시계가 멈추면 표본도 멈춘다)
  bool brokenWhileTimeInvalid(const std::string & robot, std::string & why)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    auto it = states_.find(robot);
    if (it == states_.end()) {return false;}
    const ActuationState & s = it->second.msg;
    if (std::find(s.lock_holders.begin(), s.lock_holders.end(), HANDOVER) == s.lock_holders.end()) {
      why = robot + "의 구동이 인계 잠금 상태가 아니다";
      return true;
    }
    if (s.motion == ActuationState::MOTION_MOVING) {
      why = robot + "가 움직이고 있다";
      return true;
    }
    return false;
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
    recordResult(
      goal, *result, status == Result::STATUS_SUCCEEDED ? "SUCCEEDED" : status == Result::STATUS_CANCELED ? "CANCELED" :
      status == Result::STATUS_REJECTED ? "REJECTED" : code == Result::ERROR_UNCERTAIN ? "UNCERTAIN" : "FAILED");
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
    // 실행 원장: 같은 execution_id는 한 번만 실행한다(수락을 실행 전에 남긴다)
    if (goal->execution_id.empty()) {
      if (require_assignment_) {
        finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_BAD_GOAL, "execution_id가 없다");
        return;
      }
    } else {
      std::unique_lock<std::mutex> guard(ledger_mutex_);
      auto it = recs_.find(goal->execution_id);
      if (it != recs_.end()) {
        Rec rec = it->second;
        guard.unlock();
        if (rec.digest != digestOf(*goal)) {
          result->status = Result::STATUS_REJECTED;
          result->error_code = Result::ERROR_DUPLICATE_REQUEST;
          result->message = "같은 execution_id에 다른 인자가 왔다";
          handle->abort(result);                // 원장의 기록은 건드리지 않는다
          return;
        }
        if (!terminalState(rec.state)) {
          result->status = Result::STATUS_REJECTED;
          result->error_code = Result::ERROR_DUPLICATE_REQUEST;
          result->message = "같은 execution_id가 실행 중이다";
          handle->abort(result);
          return;
        }
        // 이미 끝난 실행: 다시 움직이지 않고 기록된 결과를 돌려준다
        result->status = rec.status;
        result->error_code = rec.error_code;
        result->message = "[기록된 결과] " + rec.message;
        result->manipulation_status = rec.manip_status;
        result->manipulation_error_code = rec.manip_error;
        result->tool_holding = rec.holding;
        result->load_state = rec.load_state;
        RCLCPP_WARN(get_logger(), "[%s] 같은 실행(%s)이 다시 왔다: 다시 실행하지 않고 기록된 결과(%s)를 돌려준다",
          goal->task_id.c_str(), goal->execution_id.c_str(), rec.state.c_str());
        if (rec.status == Result::STATUS_SUCCEEDED) {
          handle->succeed(result);
        } else if (rec.status == Result::STATUS_CANCELED) {
          handle->canceled(result);
        } else {
          handle->abort(result);
        }
        return;
      }
      Rec rec;
      rec.state = "ACCEPTED";
      rec.digest = digestOf(*goal);
      rec.task_id = goal->task_id;
      rec.kind = kindName(goal->kind);
      recs_[goal->execution_id] = rec;
      if (!saveLedger()) {
        recs_.erase(goal->execution_id);
        guard.unlock();
        result->status = Result::STATUS_REJECTED;
        result->error_code = Result::ERROR_UNAVAILABLE;
        result->message = "실행 원장을 쓰지 못해 시작하지 않았다";
        handle->abort(result);
        return;
      }
    }
    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_BUSY, "다른 로컬 작업을 실행 중이다");
      return;
    }
    // 시간 유효성: 조작과 잠금 해제(물리 동작을 여는 것)는 시간이 유효할 때만 시작한다
    if (goal->kind == ExecuteLocalTask::Goal::KIND_MANIPULATE || goal->kind == ExecuteLocalTask::Goal::KIND_UNLOCK) {
      const std::string bad = timeInvalid();
      if (!bad.empty()) {
        finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_TIME_INVALID, bad + " — 시작하지 않았다");
        busy_ = false;
        return;
      }
    }
    // 배정 유효성: 물리 동작 전에 작업 관리에 확인한다
    std::string why;
    if (!checkAssignment(*goal, true, why)) {
      finish(handle, result, Result::STATUS_REJECTED, Result::ERROR_ASSIGNMENT_INVALID, why + " — 시작하지 않았다");
      busy_ = false;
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
    mg.execution_id = goal->execution_id;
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
    {
      // 보내기 전에 이 실행을 진행 중으로 둔다. 조작 서버는 수락하자마자 lease를 요청하므로 수락 응답보다 먼저 올 수 있다.
      // Goal UUID는 아직 모른다(클라이언트가 보낼 때 만든다): 첫 lease 요청이 묶고, 수락 응답으로 확인한다
      std::lock_guard<std::mutex> guard(lease_mutex_);
      active_ = ActiveManip{goal->execution_id, "", 0, 0.0, false};
    }
    auto sent = manip_client_->async_send_goal(mg, options);
    if (sent.wait_for(std::chrono::seconds(20)) != std::future_status::ready || !sent.get()) {
      {
        std::lock_guard<std::mutex> guard(lease_mutex_);
        active_.reset();
      }
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_UNAVAILABLE, "조작 서버가 Goal을 받지 않았다");
      return;
    }
    auto manip = sent.get();
    arm_stowed_ = false;                       // 지금부터 팔이 움직인다
    bool goal_mismatch = false;
    {
      std::lock_guard<std::mutex> guard(lease_mutex_);
      const std::string real = uuidHex(manip->get_goal_id());
      if (active_->goal_id.empty()) {
        active_->goal_id = real;
      } else if (active_->goal_id != real) {
        goal_mismatch = true;                  // 다른 Goal이 이 실행 ID로 lease를 받아 갔다
      }
    }
    if (goal_mismatch) {
      revokeLease("lease를 받은 Goal이 이 실행의 Goal과 다르다");
      manip_client_->async_cancel_goal(manip);
    }
    auto done = manip_client_->async_get_result(manip);

    // 실행 중 감시: 조건이 깨지거나, 작업 관리 권한을 잃거나, 취소 요청이 오면 조작을 취소시키고 그 결과를 기다린다
    bool tripped = false, canceled = false, lost_authority = false;
    std::future<std::pair<bool, std::string>> renewal;
    double next_check = steadyNow() + assignment_period_;
    while (rclcpp::ok() && done.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      if (tripped || canceled || lost_authority) {continue;}
      // 배정 다시 확인(따로 돌려 감시를 막지 않는다). 기한이 지나도록 확인되지 않으면 권한을 잃은 것이다
      if (!renewal.valid() && steadyNow() >= next_check) {
        renewal = std::async(std::launch::async, [this, goal]() {
            std::string w;
            bool ok = checkAssignment(*goal, false, w);
            return std::make_pair(ok, w);
          });
      }
      if (renewal.valid() && renewal.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        auto [ok, w] = renewal.get();
        next_check = steadyNow() + assignment_period_;
        if (!ok) {why = w;}
        if (!ok && w.find("세션이 바뀌었다") != std::string::npos) {lost_authority = true;}
        if (!ok && w.find("배정을 확인하지 않았다") != std::string::npos) {lost_authority = true;}
      }
      if (!lost_authority && authorityLeft() <= 0.0) {
        lost_authority = true;
        if (why.empty()) {why = "작업 관리 권한의 기한이 지났다";}
      }
      if (lost_authority) {
        RCLCPP_ERROR(get_logger(), "[%s] 작업 관리 권한을 잃었다: %s — lease를 철회하고 조작을 중단시킨다",
          goal->task_id.c_str(), why.c_str());
        revokeLease(why);
        manip_client_->async_cancel_goal(manip);
      } else if (handle->is_canceling()) {
        canceled = true;
        revokeLease("작업 관리의 취소 요청");
        manip_client_->async_cancel_goal(manip);
      } else if (!timeInvalid().empty()) {
        // 시간 무효(시뮬레이션 일시정지 등): 오도메트리가 멈춰 구동 상태가 UNKNOWN·오래됨이 된다. 그것만으로 조작을 끊지 않는다
        // (모든 구동 게이트가 시간 무효 동안 주행을 막는다). 받은 상태가 분명히 조건을 어길 때만 끊는다
        if (brokenWhileTimeInvalid(robot_id_, why) ||
          (!goal->partner_robot_id.empty() && brokenWhileTimeInvalid(goal->partner_robot_id, why)))
        {
          tripped = true;
          code = Result::ERROR_INTERLOCK_TRIPPED;
          RCLCPP_ERROR(get_logger(), "[%s] 실행 조건이 깨졌다(시간 무효 중): %s — 조작을 중단시킨다", goal->task_id.c_str(),
            why.c_str());
          revokeLease(why);
          manip_client_->async_cancel_goal(manip);
        }
      } else if (!ready(robot_id_, why, code) ||
        (!goal->partner_robot_id.empty() && !ready(goal->partner_robot_id, why, code)))
      {
        tripped = true;
        RCLCPP_ERROR(get_logger(), "[%s] 실행 조건이 깨졌다: %s — 조작을 중단시킨다", goal->task_id.c_str(), why.c_str());
        revokeLease(why);
        manip_client_->async_cancel_goal(manip);
      }
    }
    if (renewal.valid()) {renewal.wait();}
    {
      std::lock_guard<std::mutex> guard(lease_mutex_);
      active_.reset();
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
    if (lost_authority) {
      finish(handle, result, Result::STATUS_FAILED, Result::ERROR_ASSIGNMENT_INVALID, why + " — 조작을 중단시켰다");
    } else if (tripped) {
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
  // 실행 원장과 권한
  bool require_assignment_{true};
  double assignment_period_{1.0}, lease_cap_{2.0};
  std::string ledger_path_, a_session_, d_session_;
  std::mutex ledger_mutex_, auth_mutex_, lease_mutex_;
  std::map<std::string, Rec> recs_;
  double auth_deadline_{0.0};
  std::atomic<uint64_t> assign_seq_{0};
  std::optional<ActiveManip> active_;
  std::map<std::string, ExecutionLease::Response> lease_cache_;
  bool require_time_{true};
  double time_timeout_{3.0}, time_at_{-1.0};
  uint8_t time_state_{TimeValidity::STATE_UNKNOWN};
  std::string time_detail_;
  rclcpp::Subscription<TimeValidity>::SharedPtr time_sub_;
  rclcpp::Client<CheckAssignment>::SharedPtr assign_client_;
  rclcpp::Service<QueryExecution>::SharedPtr query_srv_;
  rclcpp::Service<ExecutionLease>::SharedPtr lease_srv_;
  rclcpp::Publisher<ExecutionLeaseRevoke>::SharedPtr revoke_pub_;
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
