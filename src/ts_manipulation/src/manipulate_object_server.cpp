// 조작 액션 서버: 물체 하나를 집거나 놓는다 (UR5e + Robotiq 2F-140, MoveIt).
//
// 로봇 namespace 아래 manipulate_object 액션(ts_interfaces/action/ManipulateObject)을 제공한다.
// 노드는 계속 떠 있고 move_group·집게 연결을 한 번만 맺는다. Goal마다 노드를 새로 띄우던 때는
// 막 시작한 노드의 관절 상태가 불완전해 첫 동작이 거부되는 일이 있었다.
//
// 좌표는 모두 로봇 차체 기준(base_link)의 물체 중심 위치다. 위에서 아래로 접근해 잡는다.
//
// 동작(operation)별 단계:
//   PICK   [관측 자세로 이동 → 인식 결과 대기]* → 집게 열기 → 집을 곳 위로 이동 → 직선 하강
//          (* 인식한 상자가 예상 지점에서 reobserve_move_offset_m 넘게 벗어나면 집지 않고 ERROR_NEED_REOBSERVATION_MOVE로
//             끝낸다: 차체를 옮기는 것은 작업 관리다, docs/reobserve.md)
//          → 집게 닫기 → 직선 상승               (* use_perception일 때만)
//   PLACE  운반 자세로 이동 → 놓을 곳 위로 직선 이동 → 직선 하강 → 집게 열기 → 직선 상승
//          → 운반 자세로 직선 후퇴 → 접은 자세
// 한 단계라도 실패하면 그 자리에서 멈추고 실패 결과를 낸다(다음 동작을 추측으로 이어가지 않는다).
// 취소 요청은 단계와 단계 사이에서만 반영한다(움직이는 도중에 끊지 않는다).
// 한 번에 Goal 하나만 수행하며, 수행 중에 온 Goal은 거절한다.
//
// 보유 판정: 들어 올린 뒤 집게 손바닥의 감지 센서로 물체를 물고 있는지 확인한다(VERIFY 단계). 물고 있지 않으면 집게를 열고
// 물러난 뒤 GRASP_FAILED로 끝낸다. 결과의 tool_holding은 확인된 사실만 담고, 확인하지 못하면 UNKNOWN이다.
//
// 현재 범위의 한계:
//   - 설계 7.5절의 배정·예산은 아직 없다.
//   - lease(설계 7.11절, 계약 5.2절): require_lease가 켜져 있으면(기본) 첫 물리 동작 전에 실행기에서 lease를 받고
//     0.5초마다 갱신한다. 기한은 요청을 보낸 시각 + lease_s다. 만료되거나 철회(executor/lease/revoke)되면 진행 중인 팔
//     동작을 멈추고(move_group stop) 다음 단계를 시작하지 않는다. 집게는 풀지 않는다. 결과는 ERROR_LEASE.
//     계약의 명령별 확인(CheckCommandLease)은 없다: 팔·집게 명령을 이 서버가 직접 내므로 단계마다 스스로 lease를 본다
//   - 같은 execution_id: 실행 중이면 거절하고, 끝났으면 다시 움직이지 않고 기록된 결과를 돌려준다(이 프로세스가 떠 있는 동안)
//   - 작업대·적재함을 MoveIt 계획 장면에 넣지 않았다. 자유 이동 구간은 물체 위 approach_height에서만 한다.
//   - 보유 판정은 손바닥 앞에 물체가 있는지만 본다. 비뚤게 물린 것이나 다른 물체를 문 것은 구분하지 못한다.

#include <deque>
#include <limits>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <ts_interfaces/action/manipulate_object.hpp>
#include <ts_interfaces/msg/execution_lease_revoke.hpp>
#include <ts_interfaces/srv/execution_lease.hpp>

using GripperCommand = control_msgs::action::GripperCommand;
using ManipulateObject = ts_interfaces::action::ManipulateObject;
using GoalHandle = rclcpp_action::ServerGoalHandle<ManipulateObject>;
using ExecutionLease = ts_interfaces::srv::ExecutionLease;
using ExecutionLeaseRevoke = ts_interfaces::msg::ExecutionLeaseRevoke;

namespace
{
double steadySeconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<typename UUID>
std::string hexOf(const UUID & uuid)
{
  char buf[3];
  std::string s;
  for (auto b : uuid) {
    snprintf(buf, sizeof(buf), "%02x", static_cast<unsigned>(b));
    s += buf;
  }
  return s;
}
}  // namespace
using moveit::planning_interface::MoveGroupInterface;

class ManipulationServer
{
public:
  explicit ManipulationServer(const rclcpp::Node::SharedPtr & node)
  : node_(node), log_(node->get_logger())
  {
    // 실행 중 매개변수 변경은 받지 않는다(이 서버는 시작할 때 읽은 값만 쓴다. 바꿔도 효과가 없는데 바뀐 것처럼
    // 보이는 것을 막는다). 선언할 때는 막지 않는다(MoveIt이 이 노드에 매개변수를 선언한다)
    param_cb_ = node_->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (node_->has_parameter(p.get_name())) {
            result.successful = false;
            result.reason = "조작 서버의 매개변수는 실행 중에 바꿀 수 없다: " + p.get_name();
          }
        }
        return result;
      });
    group_ = param<std::string>("planning_group", "arm_0");
    ee_link_ = param<std::string>("ee_link", "arm_0_tool0");
    base_frame_ = param<std::string>("base_frame", "base_link");
    stow_state_ = param<std::string>("stow_state", "stow");
    gripper_action_ = param<std::string>("gripper_action", "arm_0_gripper_controller/gripper_cmd");
    // 관측 지점에서 tool0까지의 높이. 관측 지점이 팔 받침에서 0.65 m일 때 0.55는 도달 한계에 가까워 0.50으로 둔다.
    observe_height_ = param<double>("observe_height", 0.50);
    observe_dwell_ = param<double>("observe_dwell", 2.5);     // OBSERVE: 인식 결과를 받은 뒤 관측 자세에 머무는 시간(초)
    detection_timeout_ = param<double>("detection_timeout", 15.0);
    // 재관측 이동 요구(설계 9.7절 "재관측에 차체 이동이 필요하면 C는 NEED_REOBSERVATION_MOVE와 관측 요구를 A에 보고하고
    // 로컬 Action을 종료한다"): 작업대에서 인식한 상자가 예상 지점에서 이만큼(수평, m) 넘게 벗어나면 집으러 들어가지 않는다.
    // 차체 정차가 어긋난 것이다. 0이면 끈다. C가 이동을 직접 부르지 않는다(작업 관리가 옮긴다)
    reobserve_move_offset_ = param<double>("reobserve_move_offset_m", 0.10);
    // 인식한 물체의 높이가 예상 지점과 이만큼 넘게 다르면 상자로 보지 않는다(재관측 이동을 요구하지 않는다)
    reobserve_height_tolerance_ = param<double>("reobserve_height_tolerance_m", 0.15);
    // 집을 때 공구의 방향(공구 x축이 차체 x축과 이루는 각). 집게는 180도 돌려도 같으므로 0과 π는 잡는 모양이 같다.
    // π로 두는 이유: 집게 카메라가 공구의 y축 쪽에 달려 있는데, π일 때 그쪽이 차체의 왼쪽(운송 로봇이 서는 쪽)이다.
    // 0으로 두면 적재함을 볼 때 손목을 180도 돌려야 하고, 그 동작의 경로 계획이 자주 실패했다.
    grasp_yaw_ = param<double>("grasp_yaw", M_PI);
    tcp_offset_ = param<double>("tcp_offset", 0.20);            // tool0에서 집게 패드 중심까지(개발 초깃값)
    // 물체 위에서 접근을 시작하는 높이. 0.12면 든 상자의 밑면이 적재함 테두리(높이 0.06 m)를 약 7 cm 위로 넘는다.
    // 더 높이면 적재함의 먼 자리(팔 받침에서 0.71 m 이상)는 팔이 닿지 않는다(0.20에서 역기구학 해 없음을 확인).
    approach_height_ = param<double>("approach_height", 0.12);
    carry_radius_ = param<double>("carry_radius", 0.45);        // 운반 자세: 팔 받침에서의 수평 거리(개발 초깃값)
    carry_lift_ = param<double>("carry_lift", 0.15);            // 운반 자세: 접근 높이보다 더 올리는 높이(개발 초깃값)
    carry_max_tool_z_ = param<double>("carry_max_tool_z", 0.99); // 운반 자세의 tool0 높이 상한(차체 기준, 개발 초깃값)
    gripper_open_ = param<double>("gripper_open", 0.0);        // 집게 관절 위치: 0 = 완전히 벌림
    gripper_grasp_ = param<double>("gripper_grasp", 0.26);      // 폭 0.10 m 상자를 무는 위치(개발 초깃값)
    gripper_effort_ = param<double>("gripper_effort", 40.0);
    // 집게가 이 위치보다 덜 닫혀 있으면 벌어진 것으로 본다(시작할 때 "물고 있지 않다"를 확정하는 데 쓴다)
    gripper_group_ = param<std::string>("gripper_group", "arm_0_gripper");
    gripper_holding_min_ = param<double>("gripper_holding_min", 0.05);
    gripper_holding_margin_ = param<double>("gripper_holding_margin", 0.004);
    inject_grasp_failures_ = param<int>("inject_grasp_failures", 0);   // 시험용: 처음 N번의 집기를 헛집기로 만든다
    velocity_scale_ = param<double>("velocity_scale", 0.3);     // 실행 파일 기본은 0.5(manipulation.launch.py)
    // 집기 후보 aligned: 상자가 집게 방향에서 이보다 덜 돌아가 있으면 고정 방향(fixed)과 같은 집기로 본다
    align_min_yaw_ = param<double>("align_min_yaw_deg", 5.0) * M_PI / 180.0;
    // lease(위 설명). false는 시험 하네스가 실행기 없이 이 서버를 직접 부를 때만(TS_REQUIRE_LEASE=false)
    require_lease_ = param<bool>("require_lease", true);
    lease_renew_period_ = param<double>("lease_renew_period", 0.5);
    {
      std::mt19937_64 gen(std::random_device{}());
      std::ostringstream s;
      s << std::hex << gen();
      c_session_ = s.str();
    }

    // 집게를 닫는 위치를 물체의 폭에 맞춘다. 고정 위치(gripper_grasp)는 폭 약 9.7 cm까지만 맞는다: 그보다 큰 상자는
    // 집게가 목표까지 못 닫은 채 과하게 누르는 상태가 되어, 들어 올린 뒤 초당 1~3 mm씩 미끄러지다 떨어졌다(잰 값:
    // 0.26에서는 9.8 cm부터, 0.20에서는 11.1 cm부터). 손가락 사이의 간격은 대략 opening - per_rad × 위치다.
    // 간격을 (폭 - squeeze)로 맞춘다. 누르는 깊이가 약 1 cm를 넘으면 미끄러졌다.
    gripper_adaptive_ = param<bool>("gripper_adaptive", true);
    gripper_opening_ = param<double>("gripper_opening_m", 0.140);       // 위치 0에서의 간격(개발 초깃값)
    gripper_per_rad_ = param<double>("gripper_m_per_rad", 0.20);        // 위치 1 rad마다 줄어드는 간격(잰 값에서 추정)
    gripper_squeeze_ = param<double>("gripper_squeeze_m", 0.005);       // 물체를 누르는 깊이
    // 보유 확인 때 이 시간 동안 집게 감지 센서의 거리를 지켜봐 미끄러지는 속도를 잰다. slip_fail이면 slip_max_m_s를
    // 넘는 집기를 실패로 끝낸다(기본은 재서 결과에 적기만 한다)
    slip_watch_ = param<double>("slip_watch_s", 1.0);
    slip_max_ = param<double>("slip_max_m_s", 0.0005);
    slip_fail_ = param<bool>("slip_fail", false);
    size_sub_ = node_->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "perception/box_size", 10, [this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        box_size_ = msg->vector;
        box_size_wall_time_ = std::chrono::steady_clock::now();
      });
    range_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
      "perception/in_hand_range", 10, [this](std_msgs::msg::Float32::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        hand_range_ = msg->data;
        hand_range_wall_time_ = std::chrono::steady_clock::now();
      });
    detection_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "perception/box_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        detection_ = *msg;
        detection_wall_time_ = std::chrono::steady_clock::now();
      });
    // 보유 판정: 집게 감지 센서의 결과
    verify_holding_ = param<bool>("verify_holding", true);       // false면 확인하지 않고 물었다고 가정한다(측정·시험용)
    in_hand_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "perception/in_hand", 10, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        in_hand_ = msg->data;
        in_hand_wall_time_ = std::chrono::steady_clock::now();
      });
    // 적재함 인식: 예상 자세를 보내면(tray_hint) 인식 노드가 실제 자세를 돌려준다(tray_pose)
    tray_observe_radius_ = param<double>("tray_observe_radius", 0.45);   // 관측 자세: 팔 받침에서의 수평 거리(개발 초깃값)
    tray_observe_height_ = param<double>("tray_observe_height", 0.60);   // 관측 자세: 용기 바닥에서 tool0까지의 높이(개발 초깃값)
    tray_hint_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("perception/tray_hint", 10);
    tray_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "perception/tray_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        tray_ = *msg;
        tray_wall_time_ = std::chrono::steady_clock::now();
      });
  }

  ~ManipulationServer()
  {
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  // move_group과 집게 서버에 연결한 뒤 액션 서버를 연다. 노드가 돌고 있는 상태에서 불러야 한다.
  bool start()
  {
    // move_group의 namespace를 명시한다. MoveGroupInterface는 노드의 namespace를 따르지 않고,
    // 지정하지 않으면 최상위 경로(/move_action)에서 서버를 찾는다(로봇별 namespace에서는 연결 실패).
    // 기본값은 서버를 무한정 기다리므로 제한 시간을 두고, 아직 안 떠 있으면 다시 시도한다.
    while (rclcpp::ok() && !arm_) {
      try {
        arm_ = std::make_shared<MoveGroupInterface>(
          node_, MoveGroupInterface::Options(group_, "robot_description", node_->get_namespace()),
          std::shared_ptr<tf2_ros::Buffer>(), rclcpp::Duration::from_seconds(30.0));
      } catch (const std::exception & e) {
        RCLCPP_WARN(log_, "move_group에 아직 연결하지 못했다(다시 시도): %s", e.what());
      }
    }
    if (!arm_) {
      return false;
    }
    arm_->setPoseReferenceFrame(base_frame_);
    arm_->setEndEffectorLink(ee_link_);
    arm_->setMaxVelocityScalingFactor(velocity_scale_);
    arm_->setMaxAccelerationScalingFactor(velocity_scale_);
    arm_->setPlanningTime(5.0);
    arm_->setNumPlanningAttempts(5);

    lease_client_ = node_->create_client<ExecutionLease>("executor/lease");
    revoke_sub_ = node_->create_subscription<ExecutionLeaseRevoke>(
      "executor/lease/revoke", rclcpp::QoS(10).reliable(), [this](ExecutionLeaseRevoke::ConstSharedPtr m) {onRevoke(*m);});
    gripper_ = rclcpp_action::create_client<GripperCommand>(node_, gripper_action_);
    while (rclcpp::ok() && !gripper_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_WARN(log_, "집게 액션 서버를 기다린다: %s", gripper_action_.c_str());
    }
    if (!rclcpp::ok()) {
      return false;
    }

    if (!armBase()) {
      RCLCPP_WARN(log_, "팔 받침 위치를 아직 구하지 못했다(관절 상태 미수신). 첫 동작 때 다시 구한다");
    }
    // 시작할 때의 보유 상태: 집게가 벌어져 있으면 물고 있지 않다. 그 밖에는 알 수 없다.
    if (const auto position = gripperPosition(); position && *position < gripper_holding_min_) {
      holding_ = ManipulateObject::Result::HOLDING_NO;
    }
    server_ = rclcpp_action::create_server<ManipulateObject>(
      node_, "manipulate_object",
      [this](const rclcpp_action::GoalUUID &, ManipulateObject::Goal::ConstSharedPtr goal) {
        return handleGoal(*goal);
      },
      [this](const std::shared_ptr<GoalHandle>) {
        RCLCPP_INFO(log_, "취소 요청을 받았다 — 현재 단계가 끝나면 멈춘다");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        if (worker_.joinable()) {
          worker_.join();          // 앞 Goal의 스레드는 이미 끝나 있다(busy_가 false일 때만 수락하므로)
        }
        worker_ = std::thread([this, handle] {execute(handle);});
      });
    RCLCPP_INFO(log_, "조작 액션 서버 준비됨: %s/manipulate_object (계획 그룹 %s, lease %s)",
      node_->get_namespace(), group_.c_str(), require_lease_ ? "필요" : "끔(시험 하네스)");
    return true;
  }

private:
  enum class Outcome {kDone, kFailed, kCanceled};

  // ── 실행 ID와 lease ──────────────────────────────────────────────────
  static std::string digestOf(const ManipulateObject::Goal & g)
  {
    std::ostringstream s;
    const auto & p = g.target_pose.pose.position;
    s << static_cast<int>(g.operation) << '|' << g.task_id << '|' << g.object_id << '|' << g.use_perception << '|' <<
      p.x << ',' << p.y << ',' << p.z << '|' << g.container_pose.header.frame_id << '|' << g.approach_height_m;
    return s.str();
  }

  void finishExecution(const ManipulateObject::Goal & goal, const ManipulateObject::Result & result)
  {
    if (goal.execution_id.empty()) {return;}
    std::lock_guard<std::mutex> lock(exec_mutex_);
    if (done_.size() > 2000) {done_.clear();}
    done_[goal.execution_id] = {digestOf(goal), result};
    running_exec_.clear();
  }

  // 실행기에 lease를 요청한다. 기한은 요청을 보낸 시각 + lease_s(응답 받은 시각으로 늘리지 않는다)
  bool requestLease(uint8_t kind, std::string & why)
  {
    if (!lease_client_->service_is_ready()) {
      why = "실행기의 lease 서비스가 없다";
      return false;
    }
    auto req = std::make_shared<ExecutionLease::Request>();
    {
      std::lock_guard<std::mutex> lock(lease_mutex_);
      req->request_id = c_session_ + "-" + std::to_string(++lease_seq_);
      req->kind = kind;
      req->execution_id = lease_exec_;
      req->goal_id = lease_goal_;
      req->c_session_id = c_session_;
      req->lease_generation = lease_gen_;
    }
    const double t_c = steadySeconds();
    auto future = lease_client_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(400)) != std::future_status::ready) {
      lease_client_->remove_pending_request(future);
      why = "실행기가 lease 요청에 응답하지 않았다";
      return false;                       // 무응답: 기한까지만 실행한다(늘리지 않는다)
    }
    auto res = future.get();
    std::lock_guard<std::mutex> lock(lease_mutex_);
    if (!res->granted) {
      lease_lost_ = true;
      lease_why_ = "lease 거절: " + res->reason;
      why = lease_why_;
      return false;
    }
    if (kind == ExecutionLease::Request::KIND_RENEW && res->lease_generation != lease_gen_) {
      lease_lost_ = true;
      lease_why_ = "lease 세대가 다르다";
      why = lease_why_;
      return false;
    }
    lease_gen_ = res->lease_generation;
    lease_deadline_ = std::max(lease_deadline_, t_c + res->lease_s);
    return true;
  }

  bool acquireLease(const std::string & exec, const std::string & goal_id, std::string & why)
  {
    {
      std::lock_guard<std::mutex> lock(lease_mutex_);
      lease_exec_ = exec;
      lease_goal_ = goal_id;
      lease_gen_ = 0;
      lease_deadline_ = 0.0;
      lease_lost_ = false;
      lease_why_.clear();
      lease_active_ = true;
    }
    // 실행기가 Goal을 보낸 직후라 lease 서비스가 아직 안 보일 수 있다: 잠깐 기다린다
    lease_client_->wait_for_service(std::chrono::seconds(2));
    return requestLease(ExecutionLease::Request::KIND_FIRST, why);
  }

  bool leaseValid(std::string & why)
  {
    std::lock_guard<std::mutex> lock(lease_mutex_);
    if (lease_lost_) {
      why = lease_why_;
      return false;
    }
    if (steadySeconds() > lease_deadline_) {
      why = "lease 기한이 지났다(LEASE_EXPIRED)";
      return false;
    }
    return true;
  }

  // lease를 쓰는 Goal을 실행하는 중인데 lease가 없는가. 재시도 루프가 팔을 다시 움직이기 전에 본다:
  // 철회로 멈춘 동작을 "실행 실패"로 보고 다시 실행하면 lease 없이 팔이 움직인다
  bool leaseBroken()
  {
    if (!require_lease_) {return false;}
    {
      std::lock_guard<std::mutex> lock(lease_mutex_);
      if (!lease_active_) {return false;}
    }
    std::string why;
    return !leaseValid(why);
  }

  // 실행 중 갱신. lease를 잃으면 진행 중인 팔 동작을 멈추고(다음 단계는 실행 루프가 막는다), 이 Goal이 끝날 때까지
  // 주기마다 다시 멈춘다: 실행 직전 확인과 실행 요청 사이에 철회가 오면 그때의 정지는 멈출 동작이 없어 듣지 않는다
  void renewLoop()
  {
    bool stopped = false;
    while (rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(lease_mutex_);
        if (!lease_active_) {return;}
      }
      std::string why;
      if (!stopped) {
        requestLease(ExecutionLease::Request::KIND_RENEW, why);
        if (!leaseValid(why)) {
          RCLCPP_ERROR(log_, "lease를 잃었다(%s) — 팔 동작을 멈춘다(집게는 그대로)", why.c_str());
          stopped = true;
        }
      }
      if (stopped && arm_) {arm_->stop();}
      std::this_thread::sleep_for(std::chrono::duration<double>(lease_renew_period_));
    }
  }

  void onRevoke(const ExecutionLeaseRevoke & m)
  {
    std::lock_guard<std::mutex> lock(lease_mutex_);
    if (!lease_active_ || m.execution_id != lease_exec_ || m.goal_id != lease_goal_ || m.lease_generation != lease_gen_) {
      RCLCPP_WARN(log_, "지금 것이 아닌 lease 철회를 무시한다(%s, 세대 %u)", m.execution_id.c_str(), m.lease_generation);
      return;
    }
    lease_lost_ = true;
    lease_why_ = "lease 철회(LEASE_REVOKED): " + m.reason;
    RCLCPP_ERROR(log_, "%s — 팔 동작을 멈춘다(집게는 그대로)", lease_why_.c_str());
    if (arm_) {arm_->stop();}
  }

  struct Step
  {
    const char * phase;
    const char * what;
    uint16_t error;                  // 이 단계가 실패했을 때의 오류 코드
    std::function<bool()> action;
  };

  template<typename T>
  T param(const std::string & name, const T & fallback)
  {
    if (!node_->has_parameter(name)) {
      node_->declare_parameter<T>(name, fallback);
    }
    return node_->get_parameter(name).get_value<T>();
  }

  rclcpp_action::GoalResponse handleGoal(const ManipulateObject::Goal & goal)
  {
    const auto & p = goal.target_pose.pose.position;
    const bool is_stow = goal.operation == ManipulateObject::Goal::OPERATION_STOW;
    const bool is_observe = goal.operation == ManipulateObject::Goal::OPERATION_OBSERVE;
    if (!is_stow && !is_observe && goal.operation != ManipulateObject::Goal::OPERATION_PICK &&
      goal.operation != ManipulateObject::Goal::OPERATION_PLACE)
    {
      RCLCPP_ERROR(log_, "Goal 거절: 알 수 없는 operation %u", goal.operation);
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (is_observe && (!goal.use_perception || !goal.container_pose.header.frame_id.empty())) {
      RCLCPP_ERROR(log_, "Goal 거절: OBSERVE는 use_perception = true이고 container_pose가 비어 있어야 한다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!is_stow && goal.target_pose.header.frame_id != base_frame_) {
      RCLCPP_ERROR(log_, "Goal 거절: target_pose의 좌표계가 %s가 아니다: '%s'", base_frame_.c_str(),
        goal.target_pose.header.frame_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!is_stow && (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))) {
      RCLCPP_ERROR(log_, "Goal 거절: target_pose에 유한하지 않은 값이 있다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!std::isfinite(goal.approach_height_m) || goal.approach_height_m < 0.0f) {
      RCLCPP_ERROR(log_, "Goal 거절: approach_height_m가 음수이거나 유한하지 않다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    // 용기를 보고 자리를 정하는 경우: 놓기 + 인식에는 반드시, 집기 + 인식에는 container_pose를 줬을 때
    if (goal.use_perception && (goal.operation == ManipulateObject::Goal::OPERATION_PLACE ||
      !goal.container_pose.header.frame_id.empty()))
    {
      const auto & c = goal.container_pose.pose;
      const double q_norm = std::sqrt(c.orientation.x * c.orientation.x + c.orientation.y * c.orientation.y +
          c.orientation.z * c.orientation.z + c.orientation.w * c.orientation.w);
      if (goal.container_pose.header.frame_id != base_frame_ || !std::isfinite(c.position.x + c.position.y + c.position.z) ||
        !(std::fabs(q_norm - 1.0) < 0.01))
      {
        RCLCPP_ERROR(log_, "Goal 거절: container_pose가 없거나 잘못됐다(%s 기준, 방향 포함이어야 한다)",
          base_frame_.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    if (require_lease_ && goal.execution_id.empty()) {
      RCLCPP_ERROR(log_, "Goal 거절: execution_id가 없다(lease를 받을 수 없다)");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!goal.execution_id.empty()) {
      std::lock_guard<std::mutex> lock(exec_mutex_);
      auto it = done_.find(goal.execution_id);
      if (it != done_.end() && it->second.first != digestOf(goal)) {
        RCLCPP_ERROR(log_, "Goal 거절: 같은 execution_id(%s)에 다른 인자가 왔다", goal.execution_id.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      if (goal.execution_id == running_exec_) {
        RCLCPP_ERROR(log_, "Goal 거절: 같은 execution_id(%s)가 실행 중이다", goal.execution_id.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    if (busy_.exchange(true)) {
      RCLCPP_ERROR(log_, "Goal 거절: 다른 Goal을 수행 중이다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void execute(const std::shared_ptr<GoalHandle> handle)
  {
    const auto goal = handle->get_goal();
    const bool is_pick = goal->operation == ManipulateObject::Goal::OPERATION_PICK;
    const bool is_stow = goal->operation == ManipulateObject::Goal::OPERATION_STOW;
    const bool is_observe = goal->operation == ManipulateObject::Goal::OPERATION_OBSERVE;
    const char * operation_name = is_stow ? "STOW" : is_observe ? "OBSERVE" : is_pick ? "PICK" : "PLACE";
    const auto & t = goal->target_pose.pose.position;
    RCLCPP_INFO(log_, "Goal 시작: %s, 작업 '%s', 물품 '%s', 목표 (%.3f, %.3f, %.3f)%s",
      operation_name, goal->task_id.c_str(), goal->object_id.c_str(), t.x, t.y, t.z,
      !goal->use_perception ? "" :
      !goal->container_pose.header.frame_id.empty() ? " — 카메라로 용기를 보고 위치 보정" : " — 카메라 인식으로 위치 결정");
    // 이미 끝난 실행이면 다시 움직이지 않고 기록된 결과를 돌려준다
    if (!goal->execution_id.empty()) {
      std::unique_lock<std::mutex> lock(exec_mutex_);
      auto it = done_.find(goal->execution_id);
      if (it != done_.end()) {
        auto stored = std::make_shared<ManipulateObject::Result>(it->second.second);
        lock.unlock();
        stored->message = "[기록된 결과] " + stored->message;
        RCLCPP_WARN(log_, "같은 실행(%s)이 다시 왔다: 움직이지 않고 기록된 결과를 돌려준다", goal->execution_id.c_str());
        busy_ = false;
        if (stored->status == ManipulateObject::Result::STATUS_SUCCEEDED) {
          handle->succeed(stored);
        } else if (stored->status == ManipulateObject::Result::STATUS_CANCELED) {
          handle->canceled(stored);
        } else {
          handle->abort(stored);
        }
        return;
      }
      running_exec_ = goal->execution_id;
    }
    // lease: 첫 물리 동작 전에 받는다. 받지 못하면 움직이지 않는다
    std::string lease_why;
    if (require_lease_ && !acquireLease(goal->execution_id, hexOf(handle->get_goal_id()), lease_why)) {
      auto rejected = std::make_shared<ManipulateObject::Result>();
      rejected->status = ManipulateObject::Result::STATUS_REJECTED;
      rejected->error_code = ManipulateObject::Result::ERROR_LEASE;
      rejected->message = "lease를 받지 못해 시작하지 않았다: " + lease_why;
      rejected->tool_holding = holding_;
      RCLCPP_ERROR(log_, "%s", rejected->message.c_str());
      finishExecution(*goal, *rejected);
      busy_ = false;
      handle->abort(rejected);
      return;
    }
    std::thread renewer;
    if (require_lease_) {
      renewer = std::thread([this] {renewLoop();});
    }

    // 물체 중심. PICK + 인식이면 DETECT 단계가 인식된 위치로 바꾼다(뒤 단계는 실행 시점의 값을 쓴다).
    std::vector<double> object = {t.x, t.y, t.z};
    const double approach = goal->approach_height_m > 0.0f ? goal->approach_height_m : approach_height_;
    // 용기(적재함)를 카메라로 보고 그 안의 자리를 정하는 경우
    const bool via_container = goal->use_perception && !goal->container_pose.header.frame_id.empty();
    // 집게를 내리는 방향(차체 기준)과 그렇게 정한 집기 후보. PICK + 인식에서 DETECT 단계가 정한다(그 밖에는 고정 방향).
    double tool_yaw = grasp_yaw_;
    double box_yaw = 0.0;
    std::string candidate;
    double grasp_position = gripper_grasp_, grasp_width = 0.0, slip_rate = NAN;
    const auto above = [&] {return toolDown(object[0], object[1], object[2] + approach, tool_yaw);};
    const auto at = [&] {return toolDown(object[0], object[1], object[2], tool_yaw);};
    const uint16_t motion = ManipulateObject::Result::ERROR_MOTION;
    const uint16_t gripper = ManipulateObject::Result::ERROR_GRIPPER;

    std::optional<geometry_msgs::msg::Pose> carry;     // 단계들이 실행 시점에 참조하므로 여기서 선언한다
    double move_offset = -1.0;                          // 재관측 이동이 필요해 멈췄으면 예상 지점과의 수평 거리(m)
    std::optional<geometry_msgs::msg::PoseStamped> measured_container;
    std::vector<Step> steps;
    if (is_observe) {
      // 관측만: 집기와 같은 관측 자세로 가서 인식 결과를 받고, 그 자세에 observe_dwell초 머문다. 그동안 집기 후보 게시
      // 노드가 안정된 인식 결과로 후보 묶음을 내고, Agent가 의견을 낸다. 머무는 것은 관측을 내보이는 시간이다
      // (특정 의견을 기다리는 것이 아니다: 작업 관리는 이 Goal이 끝났을 때 도착해 있는 의견만 쓴다).
      steps.push_back({"OBSERVE", "관측 자세로 이동", motion,
          [&] {return moveTo(toolDownAt(t.x, t.y, t.z + observe_height_));}});
      steps.push_back({"DETECT", "상자 인식 결과 대기", ManipulateObject::Result::ERROR_NO_DETECTION,
          [&] {return waitForDetection(object, box_yaw);}});
      steps.push_back({"DWELL", "관측 자세에 머묾", motion, [&] {
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(observe_dwell_)));
            return true;
          }});
    } else if (is_stow) {
      // 팔만 접는다. 작업 관리가 실패 뒤 복구할 때, 다음 시도를 깨끗한 자세에서 시작하려고 부른다.
      steps.push_back({"STOW", "접은 자세로 복귀", motion, [&] {return moveToNamed(stow_state_);}});
    } else if (is_pick && via_container) {
      // 용기에서 꺼내기: 용기를 보고 자리를 정한 뒤, 놓을 때와 같은 길(운반 자세 → 곧게 진입)로 들어가 집고
      // 같은 길로 나온다. 끝나면 물체를 든 채 운반 자세(용기 바깥의 높은 곳)에 멈춘다.
      steps.push_back({"OBSERVE", "용기 관측 자세로 이동", motion, [&] {
            const auto pose = containerObservePose(goal->container_pose.pose);
            return pose && moveTo(*pose);
          }});
      steps.push_back({"DETECT", "용기 인식 결과 대기", ManipulateObject::Result::ERROR_NO_DETECTION,
          [&] {return waitForContainer(goal->container_pose, object, measured_container);}});
      steps.push_back({"OPEN", "집게 열기", gripper, [&] {return release();}});
      steps.push_back({"CARRY", "운반 자세로 이동", motion, [&] {
            carry = carryPose(object, approach);
            return !carry || moveTo(*carry);
          }});
      steps.push_back({"APPROACH", "집을 곳 위로 이동", motion,
          [&] {return carry ? moveStraight(above()) : moveTo(above());}});
      steps.push_back({"DESCEND", "직선 하강", motion, [&] {return moveStraight(at());}});
      // 용기 안의 물체는 손목 카메라로 크기를 재지 못한다(용기 관측 자세에서는 용기를 본다). 이 물체를 처음 집을 때
      // 잰 폭을 쓴다. 고정 위치로 닫았더니 운송 시나리오에서 10.4 cm 상자가 초당 1 mm 안팎으로 미끄러졌다.
      steps.push_back({"GRASP", "집게 닫기", gripper, [&] {
            grasp_position = rememberedPosition(goal->object_id, grasp_width);
            return grasp(grasp_position);
          }});
      steps.push_back({"LIFT", "직선 상승", motion, [&] {return moveStraight(above());}});
      steps.push_back({"VERIFY", "보유 확인", ManipulateObject::Result::ERROR_GRASP_FAILED, [&] {return verifyHolding(slip_rate);}});
      steps.push_back({"RETRACT", "운반 자세로 후퇴", motion, [&] {return !carry || moveStraight(*carry);}});
    } else if (is_pick) {
      if (goal->use_perception) {
        // 관측 자세: 예상 지점 바로 위에서 공구가 아래를 향한다(tool0 높이 = 지점 높이 + observe_height).
        steps.push_back({"OBSERVE", "관측 자세로 이동", motion,
            [&] {return moveTo(toolDownAt(t.x, t.y, t.z + observe_height_));}});
        // 인식 결과(위치와 방향)를 받고, 그것으로 집기 후보를 확정한다(설계 7.13절: 의견은 C가 재검증하고 최종 선택한다)
        steps.push_back({"DETECT", "상자 인식 결과 대기", ManipulateObject::Result::ERROR_NO_DETECTION,
            [&] {
              if (!waitForDetection(object, box_yaw)) {
                return false;
              }
              const double off = std::hypot(object[0] - t.x, object[1] - t.y);
              if (reobserve_move_offset_ > 0.0 && std::abs(object[2] - t.z) > reobserve_height_tolerance_) {
                // 높이가 맞지 않는다: 작업대 위의 상자가 아니라 다른 것을 잡았다(카메라에 바닥이 많이 들면 바닥 위 물체를
                // 상자로 본다). 이 위치로 차체를 옮기지 않는다: 인식 실패로 끝낸다
                RCLCPP_WARN(log_, "인식한 물체의 높이 %.3f가 예상 %.3f와 %.2f m 넘게 달라 상자로 보지 않는다", object[2], t.z,
                  reobserve_height_tolerance_);
                return false;
              }
              if (reobserve_move_offset_ > 0.0 && off > reobserve_move_offset_) {
                move_offset = off;
                RCLCPP_WARN(log_, "인식한 상자가 예상 지점에서 %.3f m 벗어났다(기준 %.2f m): 집지 않고 재관측 이동을 요구한다",
                  off, reobserve_move_offset_);
                return false;
              }
              candidate = selectCandidate(*goal, box_yaw, tool_yaw);
              grasp_position = graspPosition(grasp_width);
              return true;
            }});
      }
      steps.push_back({"OPEN", "집게 열기", gripper, [&] {return release();}});
      steps.push_back({"APPROACH", "집을 곳 위로 이동", motion, [&] {
            if (moveTo(above())) {
              return true;
            }
            if (candidate != "aligned") {
              return false;
            }
            // 돌린 방향으로는 닿지 않는다: 의견을 버리고 기본 후보로 다시 간다
            RCLCPP_WARN(log_, "집기 후보 aligned로는 접근 자세에 닿지 못했다. 기본 후보(fixed)로 집는다");
            tool_yaw = grasp_yaw_;
            candidate = "fixed";
            return moveTo(above());
          }});
      steps.push_back({"DESCEND", "직선 하강", motion, [&] {return moveStraight(at());}});
      steps.push_back({"GRASP", "집게 닫기", gripper, [&] {return grasp(grasp_position);}});
      steps.push_back({"LIFT", "직선 상승", motion, [&] {return moveStraight(above());}});
      steps.push_back({"VERIFY", "보유 확인", ManipulateObject::Result::ERROR_GRASP_FAILED, [&] {return verifyHolding(slip_rate);}});
    } else {
      // 놓을 곳으로 곧장 돌아가면 팔이 놓을 곳 주변(적재함 안)을 낮게 쓸고 지나가, 먼저 놓아 둔 상자를
      // 밀어낸다(실제로 관찰했다). 그래서 놓을 곳과 같은 방향의 더 가깝고 높은 "운반 자세"까지 먼저 돌고,
      // 거기서 놓을 곳 위로 곧게 들어갔다가 같은 길로 나온다. 놓을 곳이 팔에 가까우면 운반 자세를 생략한다.
      //
      // 인식으로 놓을 때는 그 앞에 용기(적재함)를 먼저 본다: 용기 쪽으로 카메라를 향한 높은 관측 자세로 가서
      // 용기의 실제 자세를 받고, 놓을 곳을 실제 용기의 같은 자리로 옮긴다(DETECT가 object를 바꾼다).
      if (goal->use_perception) {
        steps.push_back({"OBSERVE", "용기 관측 자세로 이동", motion, [&] {
              const auto pose = containerObservePose(goal->container_pose.pose);
              return pose && moveTo(*pose);
            }});
        steps.push_back({"DETECT", "용기 인식 결과 대기", ManipulateObject::Result::ERROR_NO_DETECTION,
            [&] {return waitForContainer(goal->container_pose, object, measured_container);}});
      }
      steps.push_back({"CARRY", "운반 자세로 이동", motion, [&] {
            carry = carryPose(object, approach);   // 놓을 곳이 정해진 뒤에 계산한다
            return !carry || moveTo(*carry);
          }});
      steps.push_back({"APPROACH", "놓을 곳 위로 이동", motion,
          [&] {return carry ? moveStraight(above()) : moveTo(above());}});
      steps.push_back({"DESCEND", "직선 하강", motion, [&] {return moveStraight(at());}});
      steps.push_back({"RELEASE", "집게 열기", gripper, [&] {return release();}});
      steps.push_back({"RETREAT", "직선 상승", motion, [&] {return moveStraight(above());}});
      steps.push_back({"RETRACT", "운반 자세로 후퇴", motion, [&] {return !carry || moveStraight(*carry);}});
      steps.push_back({"STOW", "접은 자세로 복귀", motion, [&] {return moveToNamed(stow_state_);}});
    }

    auto result = std::make_shared<ManipulateObject::Result>();
    result->status = ManipulateObject::Result::STATUS_SUCCEEDED;
    result->error_code = ManipulateObject::Result::ERROR_NONE;
    result->attempt_count = 1;
    Outcome outcome = Outcome::kDone;
    auto feedback = std::make_shared<ManipulateObject::Feedback>();
    for (size_t i = 0; i < steps.size(); ++i) {
      if (require_lease_ && !leaseValid(lease_why)) {
        outcome = Outcome::kFailed;
        result->status = ManipulateObject::Result::STATUS_FAILED;
        result->error_code = ManipulateObject::Result::ERROR_LEASE;
        result->message = std::string(steps[i].what) + " 단계 앞에서 멈췄다: " + lease_why;
        result->failed_phase = steps[i].phase;
        RCLCPP_ERROR(log_, "[단계 %zu/%zu] %s 앞에서 멈춘다 — %s", i + 1, steps.size(), steps[i].what, lease_why.c_str());
        break;
      }
      if (handle->is_canceling()) {
        outcome = Outcome::kCanceled;
        result->status = ManipulateObject::Result::STATUS_CANCELED;
        result->message = std::string(steps[i].what) + " 단계 앞에서 취소로 멈췄다";
        break;
      }
      feedback->phase = steps[i].phase;
      feedback->progress_ratio = static_cast<float>(i) / static_cast<float>(steps.size());
      handle->publish_feedback(feedback);
      RCLCPP_INFO(log_, "[단계 %zu/%zu] %s", i + 1, steps.size(), steps[i].what);
      if (!steps[i].action()) {
        outcome = Outcome::kFailed;
        result->status = ManipulateObject::Result::STATUS_FAILED;
        result->error_code = steps[i].error;
        result->message = std::string(steps[i].what) + " 단계 실패";
        result->failed_phase = steps[i].phase;
        if (require_lease_ && !leaseValid(lease_why)) {     // lease를 잃어 동작을 멈춘 것이다
          result->error_code = ManipulateObject::Result::ERROR_LEASE;
          result->message = std::string(steps[i].what) + " 단계 도중 멈췄다: " + lease_why;
        }
        if (move_offset >= 0.0) {
          result->error_code = ManipulateObject::Result::ERROR_NEED_REOBSERVATION_MOVE;
          char text[160];
          snprintf(text, sizeof(text), "인식한 상자가 예상 지점에서 %.3f m 벗어나 차체를 옮긴 뒤 다시 봐야 한다", move_offset);
          result->message = text;
        }
        RCLCPP_ERROR(log_, "[단계 %zu/%zu] %s 실패 — 중단", i + 1, steps.size(), steps[i].what);
        break;
      }
    }

    // 작업대에서 인식으로 집은 물체의 폭을 기억한다: 같은 물체를 나중에 용기에서 꺼낼 때 쓴다
    if (outcome == Outcome::kDone && is_pick && !via_container && grasp_width > 0.0 && !goal->object_id.empty()) {
      if (known_width_.size() > 256) {
        known_width_.clear();
      }
      known_width_[goal->object_id] = grasp_width;
    }

    // 집다가 실패했을 때의 보유 상태를 정한다. 확인할 수 없으면 "알 수 없음"으로 두고, 추측으로 채우지 않는다.
    if (outcome == Outcome::kFailed && is_pick) {
      const std::string & phase = result->failed_phase;
      // lease를 잃어 보유 확인 앞에서 멈췄으면 확인은 하지 않은 것이다: holding_은 집기 전 값(벌린 집게 = 없음)이라
      // 헛집기로 보고 집게를 열면 들어 올린 물체를 떨어뜨린다. 들어 올린 단계와 같이 센서로만 판정하고 움직이지 않는다
      const bool verified = !(phase == "VERIFY" && result->error_code == ManipulateObject::Result::ERROR_LEASE);
      if (phase == "VERIFY" && verified && holding_ == ManipulateObject::Result::HOLDING_NO) {
        // 헛집기로 확인됐다: 물체는 제자리에 남았다. 집게를 열고, 용기에서 꺼내던 중이면 바깥으로 물러나 둔다.
        RCLCPP_WARN(log_, "집지 못했다(집게에 물체 없음). 집게를 열고 물러난다");
        moveGripper(gripper_open_);
        if (carry) {
          moveStraight(*carry);
        }
      } else if (phase == "GRASP" || phase == "LIFT" || phase == "RETRACT" || !verified) {
        const auto has = gripperHasObject();
        holding_ = !has ? ManipulateObject::Result::HOLDING_UNKNOWN : *has ? ManipulateObject::Result::HOLDING_YES : ManipulateObject::Result::HOLDING_NO;
      }
    }
    result->tool_holding = holding_;

    result->object_pose.header.frame_id = base_frame_;
    result->object_pose.header.stamp = node_->now();
    result->object_pose.pose.position.x = object[0];
    result->object_pose.pose.position.y = object[1];
    result->object_pose.pose.position.z = object[2];
    result->object_pose.pose.orientation.w = 1.0;
    result->grasp_candidate = candidate;
    result->grasp_yaw_rad = static_cast<float>(tool_yaw - grasp_yaw_);
    result->grasp_width_m = static_cast<float>(grasp_width);
    result->slip_rate_m_s = static_cast<float>(slip_rate);
    if (measured_container) {
      result->container_pose = *measured_container;
    }

    if (renewer.joinable()) {
      {
        std::lock_guard<std::mutex> lock(lease_mutex_);
        lease_active_ = false;
      }
      renewer.join();
    }
    finishExecution(*goal, *result);
    // busy_를 먼저 풀어야 결과를 받은 쪽이 곧바로 보낸 다음 Goal이 거절되지 않는다
    busy_ = false;
    if (outcome == Outcome::kDone) {
      feedback->progress_ratio = 1.0f;
      handle->publish_feedback(feedback);
      handle->succeed(result);
      RCLCPP_INFO(log_, "Goal 완료: %s", operation_name);
    } else if (outcome == Outcome::kCanceled) {
      handle->canceled(result);
      RCLCPP_WARN(log_, "Goal 취소됨: %s", result->message.c_str());
    } else {
      handle->abort(result);
      RCLCPP_ERROR(log_, "Goal 실패: %s", result->message.c_str());
    }
  }

  // 팔 받침(계획 그룹의 첫 링크)의 위치, 차체 기준. 차체에 고정돼 있어 변하지 않으므로 한 번 구해 두고 쓴다.
  // 구하려면 관절 상태를 한 번은 받아야 한다. 매번 새로 구했을 때는, 부하로 관절 상태가 잠깐 늦은 순간에
  // 관측 자세를 계산하지 못해 동작이 다시 시도해 보지도 않고 실패했다.
  std::optional<Eigen::Vector3d> armBase()
  {
    if (!arm_base_ && arm_->getPlanningFrame() == base_frame_) {
      for (int attempt = 0; attempt < 3 && !arm_base_; ++attempt) {
        if (const auto current = arm_->getCurrentState(5.0)) {
          const auto * group = current->getJointModelGroup(group_);
          arm_base_ = current->getGlobalLinkTransform(group->getLinkModelNames().front()).translation();
        }
      }
    }
    return arm_base_;
  }

  // 용기를 내려다보는 관측 자세. 팔 받침에서 용기 중심 쪽으로 tray_observe_radius 떨어진 곳, 용기 바닥에서
  // tray_observe_height 위에 공구를 둔다. 공구의 y축(카메라가 7.5 cm 치우쳐 달린 쪽이자 영상의 넓은 쪽 시야
  // ±43도의 방향)이 용기의 길이 방향을 따르도록 돌린다. 집게가 든 상자는 카메라 반대쪽 절반을 가리므로,
  // 보이는 것은 가까운 긴 변의 절반과 카메라 쪽 짧은 변 하나다. 사각형을 맞추는 데는 그것으로 충분하다.
  // (카메라를 용기 쪽으로 향하게 했을 때는 짧은 변 둘이 좁은 쪽 시야 ±29도의 가장자리에 걸려 일부만 보였고,
  //  그 때문에 길이 방향 위치가 10 mm 치우쳤다.)
  std::optional<geometry_msgs::msg::Pose> containerObservePose(const geometry_msgs::msg::Pose & container)
  {
    const auto arm_base = armBase();
    if (!arm_base) {
      return std::nullopt;
    }
    const Eigen::Vector3d & base = *arm_base;
    const double azimuth = std::atan2(container.position.y - base.y(), container.position.x - base.x());
    // 공구 y축 = (sin yaw, -cos yaw). yaw = az 이면 용기를 바라보는 방향의 오른쪽(= 용기의 길이 방향)이다.
    return toolDownAt(base.x() + std::cos(azimuth) * tray_observe_radius_,
             base.y() + std::sin(azimuth) * tray_observe_radius_,
             container.position.z + tray_observe_height_, azimuth);
  }

  // 관측 자세에 도착한 뒤 예상 자세를 인식 노드에 보내고, 새로 들어온 용기 자세를 기다린다.
  // 받으면 놓을 곳(object)을 "예상 용기에 대한 상대 위치"로 풀어 실제 용기의 같은 자리로 옮긴다.
  bool waitForContainer(
    const geometry_msgs::msg::PoseStamped & expected, std::vector<double> & object,
    std::optional<geometry_msgs::msg::PoseStamped> & measured)
  {
    rclcpp::sleep_for(std::chrono::milliseconds(1500));       // 팔이 안착할 때까지
    const auto arrived = std::chrono::steady_clock::now();
    const auto deadline = arrived + std::chrono::duration<double>(detection_timeout_);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      auto hint = expected;
      hint.header.stamp = node_->now();
      tray_hint_pub_->publish(hint);                          // 인식 노드가 늦게 떠도 받도록 계속 보낸다
      {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        if (tray_ && tray_wall_time_ > arrived && tray_->header.frame_id == base_frame_) {
          const double yaw0 = tf2::getYaw(expected.pose.orientation);
          const double yaw1 = tf2::getYaw(tray_->pose.orientation);
          // 예상 용기 좌표에서 본 놓을 곳
          const double dx = object[0] - expected.pose.position.x, dy = object[1] - expected.pose.position.y;
          const double ox = std::cos(yaw0) * dx + std::sin(yaw0) * dy;
          const double oy = -std::sin(yaw0) * dx + std::cos(yaw0) * dy;
          const double nx = tray_->pose.position.x + std::cos(yaw1) * ox - std::sin(yaw1) * oy;
          const double ny = tray_->pose.position.y + std::sin(yaw1) * ox + std::cos(yaw1) * oy;
          RCLCPP_INFO(log_, "인식된 용기 (%.3f, %.3f, %.1f도): 예상과의 차이 (%+.3f, %+.3f) m, %+.1f도 → 놓을 곳을 "
            "(%.3f, %.3f)에서 (%.3f, %.3f)로 옮긴다", tray_->pose.position.x, tray_->pose.position.y,
            yaw1 * 180.0 / M_PI, tray_->pose.position.x - expected.pose.position.x,
            tray_->pose.position.y - expected.pose.position.y, (yaw1 - yaw0) * 180.0 / M_PI,
            object[0], object[1], nx, ny);
          object[0] = nx;
          object[1] = ny;
          measured = *tray_;
          return true;
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(200));
    }
    RCLCPP_ERROR(log_, "%.0f초 안에 용기 인식 결과가 오지 않았다", detection_timeout_);
    return false;
  }

  // tool0를 (x, y, tool0_z)에 두고 공구 z축이 아래를 향하게 한 자세. yaw를 주지 않으면 집는 방향(grasp_yaw)이다.
  geometry_msgs::msg::Pose toolDownAt(double x, double y, double tool0_z) const
  {
    return toolDownAt(x, y, tool0_z, grasp_yaw_);
  }

  geometry_msgs::msg::Pose toolDownAt(double x, double y, double tool0_z, double yaw) const
  {
    tf2::Quaternion q;
    q.setRPY(M_PI, 0.0, yaw);
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = tool0_z;
    pose.orientation = tf2::toMsg(q);
    return pose;
  }

  // 물체 중심 (x, y, z)를 위에서 잡는 tool0 자세: 물체보다 tcp_offset만큼 위.
  geometry_msgs::msg::Pose toolDown(double x, double y, double z) const
  {
    return toolDownAt(x, y, z + tcp_offset_);
  }

  geometry_msgs::msg::Pose toolDown(double x, double y, double z, double yaw) const
  {
    return toolDownAt(x, y, z + tcp_offset_, yaw);
  }

  // 집기 후보를 확정한다(설계 7.13절의 "후보 확정"). 돌려주는 값은 쓰기로 한 후보의 ID이고, tool_yaw에 집게를 내릴 방향을 적는다.
  // Goal의 선호는 의견일 뿐이다. 지금의 인식 결과로 다시 확인해서, 쓸 수 없으면 기본 후보(fixed)로 집는다.
  //   fixed    집게를 고정된 방향(grasp_yaw)으로 내린다. 의견이 없을 때의 기본이다.
  //   aligned  집게를 상자의 변에 맞춰 돌려서 내린다(grasp_yaw + 인식된 상자의 방향).
  std::string selectCandidate(const ManipulateObject::Goal & goal, double box_yaw, double & tool_yaw) const
  {
    tool_yaw = grasp_yaw_;
    if (!goal.has_candidate_preference || goal.preferred_candidate_id == "fixed") {
      return "fixed";
    }
    if (goal.preferred_candidate_id != "aligned") {
      RCLCPP_WARN(log_, "모르는 집기 후보 '%s': 기본 후보(fixed)로 집는다", goal.preferred_candidate_id.c_str());
      return "fixed";
    }
    if (!std::isfinite(box_yaw) || std::abs(box_yaw) > M_PI / 4.0 + 0.02) {
      RCLCPP_WARN(log_, "인식된 상자의 방향을 쓸 수 없다(%.2f rad): 기본 후보(fixed)로 집는다", box_yaw);
      return "fixed";
    }
    if (std::abs(box_yaw) < align_min_yaw_) {
      RCLCPP_INFO(log_, "상자가 %.1f도밖에 돌아가 있지 않다: 고정 방향과 같은 집기다(fixed)", box_yaw * 180.0 / M_PI);
      return "fixed";
    }
    tool_yaw = grasp_yaw_ + box_yaw;
    RCLCPP_INFO(log_, "집기 후보 aligned: 집게를 %.1f도 돌려서 내린다", box_yaw * 180.0 / M_PI);
    return "aligned";
  }

  // 놓을 물체 중심에 대한 운반 자세: 팔 받침에서 본 방향은 같고, 거리는 carry_radius, 높이는 접근 높이보다
  // carry_lift만큼 위. 물체가 carry_radius + 0.05 m보다 가깝거나 팔 상태를 알 수 없으면 비어 있다.
  std::optional<geometry_msgs::msg::Pose> carryPose(const std::vector<double> & object, double approach)
  {
    const auto arm_base = armBase();
    if (!arm_base) {
      return std::nullopt;
    }
    const Eigen::Vector3d & base = *arm_base;
    const double dx = object[0] - base.x(), dy = object[1] - base.y();
    const double radius = std::hypot(dx, dy);
    if (radius < carry_radius_ + 0.05) {
      return std::nullopt;
    }
    // 높이는 접근 높이보다 carry_lift만큼 위. 다만 높은 곳(선반 2단)에 놓을 때는 그만큼 올리면 팔이 닿지 않으므로
    // carry_max_tool_z(이 거리에서 닿는 것을 확인한 높이)를 넘지 않게 한다.
    return toolDownAt(base.x() + dx / radius * carry_radius_, base.y() + dy / radius * carry_radius_,
             std::min(object[2] + tcp_offset_ + approach + carry_lift_, carry_max_tool_z_));
  }

  // 관측 자세에 도착한 뒤에 새로 들어온 인식 결과를 기다려 물체 위치로 쓴다.
  // 팔이 움직이는 동안의 결과는 카메라 자세가 달라 쓸 수 없으므로, 도착 후 잠깐 안착시킨 다음의 것만 받는다.
  // 인식된 상자의 중심을 object에, 방향(차체 기준 z축 둘레, -45~45도)을 box_yaw에 적는다.
  bool waitForDetection(std::vector<double> & object, double & box_yaw)
  {
    rclcpp::sleep_for(std::chrono::milliseconds(1500));
    const auto arrived = std::chrono::steady_clock::now();
    const auto deadline = arrived + std::chrono::duration<double>(detection_timeout_);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        if (detection_ && detection_wall_time_ > arrived) {
          if (detection_->header.frame_id != base_frame_) {
            RCLCPP_ERROR(log_, "인식 결과의 좌표계가 %s가 아니다: %s", base_frame_.c_str(),
              detection_->header.frame_id.c_str());
            return false;
          }
          const auto & p = detection_->pose.position;
          object = {p.x, p.y, p.z};
          const auto & q = detection_->pose.orientation;
          box_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          RCLCPP_INFO(log_, "인식된 상자 중심 (%.3f, %.3f, %.3f), 방향 %.1f도", p.x, p.y, p.z, box_yaw * 180.0 / M_PI);
          return true;
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    RCLCPP_ERROR(log_, "%.0f초 안에 인식 결과가 오지 않았다", detection_timeout_);
    return false;
  }

  // 계획의 시작점을 '지금 막 받은' 관절 상태로 맞춘다. 앞 동작이 끝난 직후에는 팔이 아직 미세하게
  // 움직이고 인터페이스가 가진 상태도 한 박자 늦어서, 그대로 계획하면 move_group이
  // "시작점이 현재 상태와 0.01 rad 넘게 다르다"며 실행을 거부한다.
  void syncStartState()
  {
    rclcpp::sleep_for(std::chrono::milliseconds(800));       // 안착 대기
    const auto state = arm_->getCurrentState(3.0);           // 새 관절 상태를 기다려 받는다
    if (state) {
      arm_->setStartState(*state);
    } else {
      RCLCPP_WARN(log_, "현재 관절 상태를 받지 못해 인터페이스의 마지막 상태로 계획한다");
      arm_->setStartStateToCurrentState();
    }
  }

  // 이미 설정된 목표로 계획하고 실행한다. 계획이나 실행이 거부되면 다시 계획해 본다.
  // 시작점은 비워 둬서 move_group이 직접 관측한 현재 상태를 쓰게 한다
  // (거부는 움직이기 전에 일어나므로 다시 시도해도 안전하다).
  //
  // 계획기: 먼저 Pilz의 PTP(관절 공간에서 시작과 목표를 곧게 잇는 방식)를 쓴다. 같은 입력이면 항상 같은
  // 경로가 나오고 팔이 필요한 만큼만 움직인다. PTP가 두 번 실패하면(중간 자세의 충돌 등) OMPL로 넘어간다.
  // OMPL은 무작위 탐색이라 경로가 매번 다르고 크게 돌아가기도 한다. 상자를 든 채 그런 경로로 움직이다
  // 떨어뜨린 적이 있어서 기본으로 쓰지 않는다.
  bool planAndExecute()
  {
    for (int attempt = 1; attempt <= kPlanAttempts; ++attempt) {
      rclcpp::sleep_for(std::chrono::milliseconds(800));     // 앞 동작의 안착 대기
      if (leaseBroken()) {
        RCLCPP_ERROR(log_, "lease가 없어 팔을 움직이지 않는다");
        return false;
      }
      const bool ptp = attempt <= 2;
      arm_->setPlanningPipelineId(ptp ? "pilz" : "ompl");
      arm_->setPlannerId(ptp ? "PTP" : "");
      if (!ptp) {
        RCLCPP_WARN(log_, "PTP로 계획하지 못해 OMPL로 계획한다(경로가 돌아갈 수 있다)");
      }
      arm_->setStartStateToCurrentState();
      MoveGroupInterface::Plan plan;
      if (arm_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_WARN(log_, "경로 계획 실패 (%d/%d)", attempt, kPlanAttempts);
      } else if (leaseBroken()) {                     // 계획하는 동안 철회됐을 수 있다
        RCLCPP_ERROR(log_, "lease가 없어 계획한 경로를 실행하지 않는다");
        return false;
      } else if (arm_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        return true;
      } else {
        RCLCPP_WARN(log_, "경로 실행 거부 또는 실패 (%d/%d)", attempt, kPlanAttempts);
      }
      rclcpp::sleep_for(std::chrono::seconds(2));
    }
    return false;
  }

  // 공구 자세 목표를 관절 목표로 바꾼다: 현재 관절값에서 출발해 역기구학을 풀고, 여러 해 가운데
  // 현재 자세에서 관절이 가장 덜 움직이는 것을 고른다. 성공하면 관절 목표가 설정되고 true.
  // 자세 목표를 그대로 넘기면 PTP 계획기가 역기구학을 한 번만 시도해 해를 못 찾는 일이 있었고,
  // 그러면 무작위 계획기로 넘어가 경로가 돌아갔다.
  bool setNearestJointTarget(const geometry_msgs::msg::Pose & target)
  {
    const auto current = arm_->getCurrentState(3.0);
    if (!current || arm_->getPlanningFrame() != base_frame_) {
      return false;
    }
    const auto * group = current->getJointModelGroup(group_);
    std::vector<double> now, best;
    current->copyJointGroupPositions(group, now);
    // 풀이의 출발값: 위에서 잡는 자세끼리는 어깨 회전(첫 관절)만 목표 방향으로 돌리면 거의 해가 된다.
    // 그래서 팔 받침에서 본 방향이 현재 공구 위치에서 목표까지 얼마나 도는지 구해 첫 관절에 더한다.
    // (현재 관절값 그대로 출발하면 90도쯤 떨어진 목표에서 수치 풀이가 자주 실패했다.)
    const auto & base = current->getGlobalLinkTransform(group->getLinkModelNames().front()).translation();
    const double target_azimuth = std::atan2(target.position.y - base.y(), target.position.x - base.x());
    const auto tool_azimuth = [&](const moveit::core::RobotState & st) {
        const auto & t = st.getGlobalLinkTransform(ee_link_).translation();
        return std::atan2(t.y() - base.y(), t.x() - base.x());
      };
    const double turn = std::remainder(target_azimuth - tool_azimuth(*current), 2.0 * M_PI);
    // 손목 끝 관절의 출발값: 어깨가 turn만큼 돌면 공구도 같이 돈다. 목표의 공구 방향이 지금과 spin만큼 다르다면
    // 손목 끝 관절이 그 차이(spin - turn)를 메워야 한다. 관절의 회전 방향 부호는 자세에 따라 달라 양쪽을 다 넣는다.
    const auto & tool_rotation = current->getGlobalLinkTransform(ee_link_).rotation();
    tf2::Quaternion target_q;
    tf2::fromMsg(target.orientation, target_q);
    const tf2::Vector3 target_x = tf2::quatRotate(target_q, tf2::Vector3(1, 0, 0));
    const double spin = std::remainder(
      std::atan2(target_x.y(), target_x.x()) - std::atan2(tool_rotation(1, 0), tool_rotation(0, 0)), 2.0 * M_PI);
    const double wrist = std::remainder(spin - turn, 2.0 * M_PI);
    std::vector<std::vector<double>> seeds;
    for (int k = 0; k < 6; ++k) {
      std::vector<double> seed = now;
      seed.front() += turn;
      seed.back() += (k % 3 == 0 ? -wrist : k % 3 == 1 ? wrist : 0.0);
      seeds.push_back(seed);
    }
    seeds.push_back(now);
    // 추가 출발값(2026-12-03): 놓기 전 용기 관측 자세처럼 집은 자리에서 옆으로 크게 도는 목표는 위 출발값으로
    // 3 rad 안의 해를 못 찾을 때가 있었고, 그러면 자세 목표를 무작위 계획기에 넘겨 팔이 크게 돌거나 몸에 부딪히는
    // 경로가 나왔다(Isaac 운송에서 계획 실패 9회, 그 동작 중 상자가 빠짐). 지난번에 같은 쪽으로 성공한 관절 해와,
    // 접은 자세를 목표 방향으로 돌린 관절값에서도 풀어 본다
    for (const auto & q : last_targets_) {
      if (q.size() == now.size()) {
        seeds.push_back(q);
      }
    }
    const auto stow = arm_->getNamedTargetValues(stow_state_);
    if (!stow.empty()) {
      std::vector<double> seed = now;
      const auto & names = group->getVariableNames();
      bool complete = names.size() == seed.size();
      for (size_t i = 0; complete && i < names.size(); ++i) {
        const auto it = stow.find(names[i]);
        complete = it != stow.end();
        if (complete) {
          seed[i] = it->second;
        }
      }
      if (complete) {
        moveit::core::RobotState folded(*current);
        folded.setJointGroupPositions(group, seed);
        folded.update();
        seed.front() += std::remainder(target_azimuth - tool_azimuth(folded), 2.0 * M_PI);
        seeds.push_back(seed);
      }
    }
    // 어느 관절이든 kNearMove(rad)보다 많이 도는 해는 되도록 쓰지 않는다. 그런 해밖에 없어도 버리지 않고
    // 가장 덜 움직이는 관절 해를 쓴다: 목표 관절값이 정해져 있어 무작위 자세 목표보다 동작을 예측할 수 있다
    double best_move = std::numeric_limits<double>::infinity();
    int solved = 0;
    for (const auto & seed : seeds) {
      if (best_move < 2.0) {
        break;
      }
      moveit::core::RobotState trial(*current);
      trial.setJointGroupPositions(group, seed);
      if (!trial.setFromIK(group, target, ee_link_, 0.1)) {
        continue;
      }
      ++solved;
      std::vector<double> q;
      trial.copyJointGroupPositions(group, q);
      double move = 0.0;
      for (size_t i = 0; i < q.size(); ++i) {
        move = std::max(move, std::fabs(q[i] - now[i]));
      }
      if (move < best_move) {
        best_move = move;
        best = q;
      }
    }
    if (best.empty()) {
      RCLCPP_WARN(log_, "역기구학 해 없음: 출발값 %zu개 모두 실패", seeds.size());
      return false;
    }
    if (best_move > kNearMove) {
      RCLCPP_WARN(log_, "가까운 역기구학 해가 없어 가장 덜 움직이는 해를 쓴다: 최대 관절 이동 %.2f rad(풀린 출발값 %d/%zu)",
        best_move, solved, seeds.size());
    }
    if (!arm_->setJointValueTarget(best)) {
      return false;
    }
    pending_target_ = best;
    return true;
  }

  bool moveTo(const geometry_msgs::msg::Pose & target)
  {
    pending_target_.clear();
    if (!setNearestJointTarget(target)) {
      // 해가 하나도 없으면 접은 자세(알려진 관절 자세)로 간 뒤 그 자리에서 다시 푼다. 그래도 없을 때만 자세 목표를
      // 계획기에 그대로 넘긴다(무작위 계획기로 가면 경로가 크게 돌 수 있다)
      RCLCPP_WARN(log_, "역기구학 해를 찾지 못해 접은 자세를 거쳐 다시 푼다");
      if (!moveToNamed(stow_state_) || !setNearestJointTarget(target)) {
        RCLCPP_WARN(log_, "그래도 해를 찾지 못해 자세 목표를 계획기에 그대로 넘긴다");
        arm_->setPoseTarget(target, ee_link_);
      }
    }
    if (!planAndExecute()) {
      RCLCPP_ERROR(log_, "이동 실패 (%.3f, %.3f, %.3f)", target.position.x, target.position.y, target.position.z);
      return false;
    }
    if (!pending_target_.empty()) {                 // 성공한 관절 해를 다음 풀이의 출발값으로 기억한다(최근 몇 개)
      last_targets_.push_front(pending_target_);
      if (last_targets_.size() > 4) {
        last_targets_.pop_back();
      }
    }
    return true;
  }

  bool moveToNamed(const std::string & name)
  {
    arm_->setNamedTarget(name);
    return planAndExecute();
  }

  // 현재 자세에서 목표까지 공구를 직선으로 움직인다(접근·이탈용).
  // 직선 경로 계산은 이 노드가 시작점을 보내야 하므로, 새 관절 상태를 기다려 받은 뒤 쓴다.
  bool moveStraight(const geometry_msgs::msg::Pose & target)
  {
    for (int attempt = 1; attempt <= kPlanAttempts; ++attempt) {
      if (leaseBroken()) {
        RCLCPP_ERROR(log_, "lease가 없어 팔을 움직이지 않는다");
        return false;
      }
      syncStartState();
      moveit_msgs::msg::RobotTrajectory trajectory;
      const double fraction = arm_->computeCartesianPath({target}, 0.01, trajectory);
      if (fraction < 0.98) {
        RCLCPP_WARN(log_, "직선 경로 %.0f%% (%d/%d)", fraction * 100.0, attempt, kPlanAttempts);
      } else if (leaseBroken()) {                     // 시작 자세를 기다리고 경로를 계산하는 동안 철회됐을 수 있다
        RCLCPP_ERROR(log_, "lease가 없어 계산한 직선 경로를 실행하지 않는다");
        return false;
      } else if (arm_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS) {
        return true;
      } else {
        RCLCPP_WARN(log_, "직선 경로 실행 거부 또는 실패 (%d/%d)", attempt, kPlanAttempts);
      }
      rclcpp::sleep_for(std::chrono::seconds(2));
    }
    return false;
  }

  // 집게 관절의 지금 위치(0 = 완전히 벌림). 관절 상태를 받지 못하면 비어 있다.
  std::optional<double> gripperPosition()
  {
    for (int attempt = 0; attempt < 3; ++attempt) {
      const auto state = arm_->getCurrentState(3.0);
      if (!state) {
        continue;
      }
      if (gripper_joint_.empty()) {
        const auto * group = state->getJointModelGroup(gripper_group_);
        if (!group || group->getActiveJointModelNames().empty()) {
          return std::nullopt;
        }
        gripper_joint_ = group->getActiveJointModelNames().front();
      }
      return state->getVariablePosition(gripper_joint_);
    }
    return std::nullopt;
  }

  // 집게가 물체를 물고 있는가. 집게 손바닥의 감지 센서 판정(perception/in_hand, ts_perception/hand_monitor)을 쓴다:
  // 물고 있으면 손바닥 바로 앞에 물체 윗면이 잡힌다. since 이후에 온 판정만 쓰고, wait초 안에 오지 않으면
  // 비어 있다(알 수 없음).
  // 집게 관절 위치로는 가릴 수 없었다: 닫는 목표 위치가 상자 폭에 맞춰져 있어, 상자를 물었을 때도 조금 지나면
  // 목표 위치까지 닫힌다. 그 값으로 판정했더니 잘 문 상자를 "물고 있지 않다"고 보고 도로 내려놓았다.
  std::optional<bool> gripperHasObject(std::chrono::steady_clock::time_point since, double wait)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait);
    while (rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        if (in_hand_ && in_hand_wall_time_ > since) {
          return *in_hand_;
        }
      }
      if (std::chrono::steady_clock::now() > deadline) {
        break;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    return std::nullopt;
  }

  std::optional<bool> gripperHasObject()
  {
    return gripperHasObject(std::chrono::steady_clock::now(), 4.0);
  }

  // 집게를 닫을 위치: 인식된 물체의 폭에 맞춘다. 폭을 모르거나 gripper_adaptive가 꺼져 있으면 고정 위치다.
  // 폭은 상자의 변의 길이다. 돌아가 있는 상자를 고정 방향으로 집을 때도 변의 길이를 쓴다: 손가락이 닫히면서 상자를
  // 돌려 맞추기 때문이다. 모서리 사이의 길이(변 × (cos + sin))로 닫았더니 20회 모두 물지 못했다.
  // 정육면체 상자로만 확인했다: 변의 길이가 서로 다르면 어느 변을 무는지 가려야 한다(지금은 두 변의 평균).
  double graspPosition(double & width)
  {
    width = 0.0;
    if (!gripper_adaptive_) {
      return gripper_grasp_;
    }
    {
      std::lock_guard<std::mutex> lock(detection_mutex_);
      const auto age = std::chrono::steady_clock::now() - box_size_wall_time_;
      if (!box_size_ || age > std::chrono::seconds(2) || !(box_size_->x > 0.02) || !(box_size_->y > 0.02)) {
        RCLCPP_WARN(log_, "물체의 크기를 받지 못했다. 집게를 고정 위치 %.3f로 닫는다", gripper_grasp_);
        return gripper_grasp_;
      }
      width = 0.5 * (box_size_->x + box_size_->y);
    }
    return positionForWidth(width);
  }

  double positionForWidth(double width) const
  {
    const double position = std::clamp((gripper_opening_ - (width - gripper_squeeze_)) / gripper_per_rad_,
        gripper_holding_min_ + 0.01, 0.60);
    RCLCPP_INFO(log_, "물체의 폭 %.3f m → 집게를 %.3f까지 닫는다(고정 위치는 %.3f)", width, position, gripper_grasp_);
    return position;
  }

  // 용기에서 꺼낼 때: 이 물체를 작업대에서 집을 때 잰 폭. 모르면 고정 위치다.
  double rememberedPosition(const std::string & object_id, double & width)
  {
    width = 0.0;
    const auto it = known_width_.find(object_id);
    if (!gripper_adaptive_ || it == known_width_.end()) {
      RCLCPP_WARN(log_, "물체 %s의 폭을 모른다. 집게를 고정 위치 %.3f로 닫는다", object_id.c_str(), gripper_grasp_);
      return gripper_grasp_;
    }
    width = it->second;
    return positionForWidth(width);
  }

  // 집게 감지 센서가 방금 잰 거리(m). since 이후에 온 값이 wait초 안에 없으면 비어 있다.
  std::optional<double> handRange(std::chrono::steady_clock::time_point since, double wait)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait);
    while (rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(detection_mutex_);
        if (hand_range_ && hand_range_wall_time_ > since) {
          return *hand_range_;
        }
      }
      if (std::chrono::steady_clock::now() > deadline) {
        break;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    return std::nullopt;
  }

  // 들어 올린 뒤에 확인한다: 들다가 놓쳤거나 처음부터 허공을 물었으면 카메라 앞에 물체가 없다.
  // 물고 있으면 slip_watch초 동안 센서 거리를 지켜봐 미끄러지는 속도를 slip_rate에 적는다.
  bool verifyHolding(double & slip_rate)
  {
    slip_rate = NAN;
    if (!verify_holding_) {
      holding_ = ManipulateObject::Result::HOLDING_YES;
      RCLCPP_WARN(log_, "보유 확인을 생략한다(verify_holding = false): 물고 있다고 가정한다");
      return true;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(700));      // 팔이 멈추고 영상이 새로 올 때까지
    const auto has = gripperHasObject();
    if (!has) {
      holding_ = ManipulateObject::Result::HOLDING_UNKNOWN;
      RCLCPP_ERROR(log_, "집게 감지 센서의 판정을 받지 못해 보유 여부를 알 수 없다");
      return false;
    }
    holding_ = *has ? ManipulateObject::Result::HOLDING_YES : ManipulateObject::Result::HOLDING_NO;
    RCLCPP_INFO(log_, "보유 확인(집게 감지 센서): %s", *has ? "물고 있다" : "물고 있지 않다");
    if (!*has || slip_watch_ <= 0.0) {
      return *has;
    }
    const auto began = std::chrono::steady_clock::now();
    const auto first = handRange(began, 1.0);
    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(slip_watch_)));
    const auto later = std::chrono::steady_clock::now();
    const auto still = gripperHasObject(later, 2.0);
    const auto last = handRange(later, 1.0);
    if (still && !*still) {
      holding_ = ManipulateObject::Result::HOLDING_NO;
      RCLCPP_ERROR(log_, "보유 확인 중에 물체를 놓쳤다");
      return false;
    }
    if (first && last && std::isfinite(*first) && std::isfinite(*last)) {
      slip_rate = (*last - *first) / std::chrono::duration<double>(later - began).count();
      const bool slipping = slip_rate > slip_max_;
      RCLCPP_INFO(log_, "센서 거리 %.3f → %.3f m (%.1f mm/s)%s", *first, *last, slip_rate * 1000.0,
        slipping ? ": 미끄러지고 있다" : "");
      if (slipping && slip_fail_) {
        RCLCPP_ERROR(log_, "물체가 미끄러지고 있어 실패로 끝낸다(slip_fail)");
        return false;
      }
    }
    return true;
  }

  bool grasp(double position)
  {
    if (inject_grasp_failures_ > 0) {
      // 시험용 고장 주입(inject_grasp_failures): 집게를 닫지 않아 헛집기를 만든다. 운용에서는 0이다.
      --inject_grasp_failures_;
      RCLCPP_WARN(log_, "[시험용 고장 주입] 이번 집기는 집게를 닫지 않는다");
      return moveGripper(gripper_open_);
    }
    return moveGripper(position);
  }

  // 집게를 연다. 열렸으면 물고 있지 않은 것이 확실하다.
  bool release()
  {
    if (!moveGripper(gripper_open_)) {
      holding_ = ManipulateObject::Result::HOLDING_UNKNOWN;
      return false;
    }
    holding_ = ManipulateObject::Result::HOLDING_NO;
    return true;
  }

  bool moveGripper(double position)
  {
    GripperCommand::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = gripper_effort_;
    auto goal_future = gripper_->async_send_goal(goal);
    if (goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready || !goal_future.get()) {
      RCLCPP_ERROR(log_, "집게 목표가 수락되지 않았다");
      return false;
    }
    auto result_future = gripper_->async_get_result(goal_future.get());
    if (result_future.wait_for(std::chrono::seconds(15)) != std::future_status::ready) {
      RCLCPP_ERROR(log_, "집게 결과가 시간 안에 오지 않았다");
      return false;
    }
    const auto wrapped = result_future.get();
    // 물체에 막혀 목표 위치에 못 가는 것(stalled)은 잡은 상태로 본다. 그 밖의 실패만 오류로 처리한다.
    const bool ok = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED ||
      (wrapped.result && wrapped.result->stalled);
    RCLCPP_INFO(log_, "집게 위치 %.3f (목표 %.3f, 막힘 %s)", wrapped.result ? wrapped.result->position : NAN,
      position, wrapped.result && wrapped.result->stalled ? "예" : "아니오");
    rclcpp::sleep_for(std::chrono::milliseconds(700));   // 접촉이 안정될 때까지 잠깐 기다린다
    return ok;
  }

  static constexpr int kPlanAttempts = 4;

  rclcpp::Node::SharedPtr node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Logger log_;
  std::shared_ptr<MoveGroupInterface> arm_;
  // 실행 ID와 lease
  bool require_lease_{true};
  double lease_renew_period_{0.5};
  std::string c_session_;
  std::mutex exec_mutex_, lease_mutex_;
  std::map<std::string, std::pair<std::string, ManipulateObject::Result>> done_;   // 실행 ID -> (인자 요약, 결과)
  std::string running_exec_;
  std::string lease_exec_, lease_goal_, lease_why_;
  uint32_t lease_gen_{0};
  uint64_t lease_seq_{0};
  double lease_deadline_{0.0};
  bool lease_lost_{false}, lease_active_{false};
  rclcpp::Client<ExecutionLease>::SharedPtr lease_client_;
  rclcpp::Subscription<ExecutionLeaseRevoke>::SharedPtr revoke_sub_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
  rclcpp_action::Server<ManipulateObject>::SharedPtr server_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr detection_sub_;
  std::mutex detection_mutex_;
  std::optional<geometry_msgs::msg::PoseStamped> detection_;
  std::chrono::steady_clock::time_point detection_wall_time_;
  std::atomic<bool> busy_{false};
  std::thread worker_;
  std::string group_, ee_link_, base_frame_, stow_state_, gripper_action_;
  std::deque<std::vector<double>> last_targets_;   // 최근 성공한 공구 자세 이동의 관절 해(역기구학 출발값)
  std::vector<double> pending_target_;             // 지금 계획 중인 관절 해
  static constexpr double kNearMove = 3.0;         // 가까운 해로 보는 관절 이동 상한(rad)
  double observe_height_{0.55}, detection_timeout_{15.0}, observe_dwell_{2.5}, reobserve_move_offset_{0.10};
  double reobserve_height_tolerance_{0.15};
  double grasp_yaw_{M_PI}, tcp_offset_{0.2}, approach_height_{0.12}, align_min_yaw_{0.087};
  double carry_radius_{0.45}, carry_lift_{0.15}, carry_max_tool_z_{0.99};
  std::optional<Eigen::Vector3d> arm_base_;
  std::string gripper_group_, gripper_joint_;
  double gripper_holding_min_{0.05}, gripper_holding_margin_{0.004};
  int inject_grasp_failures_{0};
  bool verify_holding_{true};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr in_hand_sub_;
  std::optional<bool> in_hand_;
  std::chrono::steady_clock::time_point in_hand_wall_time_;
  bool gripper_adaptive_{true}, slip_fail_{false};
  double gripper_opening_{0.140}, gripper_per_rad_{0.20}, gripper_squeeze_{0.005}, slip_watch_{1.0}, slip_max_{0.0005};
  std::map<std::string, double> known_width_;      // 물체 ID → 작업대에서 집을 때 잰 폭(m). 실행 스레드에서만 쓴다
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr size_sub_;
  std::optional<geometry_msgs::msg::Vector3> box_size_;
  std::chrono::steady_clock::time_point box_size_wall_time_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr range_sub_;
  std::optional<double> hand_range_;
  std::chrono::steady_clock::time_point hand_range_wall_time_;
  uint8_t holding_{ManipulateObject::Result::HOLDING_UNKNOWN};      // 지금 물체를 물고 있는가(확인된 사실만)
  double tray_observe_radius_{0.45}, tray_observe_height_{0.60};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tray_hint_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tray_sub_;
  std::optional<geometry_msgs::msg::PoseStamped> tray_;
  std::chrono::steady_clock::time_point tray_wall_time_;
  double gripper_open_{0.0}, gripper_grasp_{0.26}, gripper_effort_{40.0}, velocity_scale_{0.3};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "manipulation_server", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  // MoveGroupInterface와 액션 처리 모두 노드가 돌고 있어야 한다. 동작은 Goal별 스레드에서 수행한다.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] {executor.spin();});

  int code = 0;
  {
    ManipulationServer server(node);
    if (server.start()) {
      spinner.join();              // Ctrl-C로 executor가 멈출 때까지 서비스한다
    } else {
      code = 1;
      executor.cancel();
      spinner.join();
    }
  }
  rclcpp::shutdown();
  return code;
}
