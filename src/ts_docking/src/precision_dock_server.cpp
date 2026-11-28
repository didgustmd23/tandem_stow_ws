// 정밀 정차 액션 서버: 가까이 와 있는 차체를 목표 자세에 저속으로 정확히 세운다 (Husky A200, 차동 구동).
//
// 로봇 namespace 아래 dock_at_pose 액션(ts_interfaces/action/DockAtPose)을 제공한다.
// Nav2는 목표 근처(허용 오차 0.10 m)까지만 데려다주므로, 작업대 앞처럼 몇 cm가 필요한 곳은 이 서버가 마무리한다.
//
// 방법: 목표 자세를 지나고 목표 방향을 향하는 직선(접근선)을 기준으로 오차 세 개를 계속 계산한다.
//   along  접근선 방향으로 남은 거리(양수 = 목표에 못 미침)
//   cross  접근선에서 옆으로 벗어난 거리(양수 = 왼쪽)
//   head   접근선 방향 대비 차체 방향
// 단계:
//   ALIGN      진행할 방향과 차체 방향이 많이 다르면 제자리에서 먼저 돈다
//   APPROACH   접근선으로 붙으면서 저속 전진(지나쳤으면 후진)해 along을 0으로 만든다
//   FINAL_YAW  제자리에서 목표 방향으로 돈다
//   SETTLE     멈춰서 오차를 다시 잰다. 허용 오차 안이면 성공
//   BACKOFF    옆 방향 오차가 남았으면 접근선을 따라 뒤로 물러났다가 다시 들어온다(횟수 제한)
// 차체 위치를 얻는 방법은 두 가지다.
//   정차 기준선(Goal의 reference_edge)이 있으면: 전방 라이다 스캔에서 그 면(예: 작업대 앞면)을 찾아
//     면에 대한 차체 자세를 직접 잰다. 지도 위치 추정이 틀려 있어도 작업대에 대해서는 정확히 선다.
//   없으면: map→base_link 변환(AMCL + 주행 기록)만 쓴다. 이때 실제 정차 정밀도는 위치 추정 오차만큼
//     나빠진다(도크 앞에서 0.2 m 틀린 것을 관찰했다).
//
// 멈추는 조건: 취소 요청, 제한 시간 초과, 위치 추정이 끊김. 어느 경우든 속도 0을 보낸 뒤 끝낸다.
// 한 번에 Goal 하나만 수행하며, 수행 중에 온 Goal은 거절한다.
//
// 현재 범위의 한계:
//   - 장애물을 보지 않는다(라이다는 기준선 측정에만 쓴다). 접근선 위가 비어 있다는 것은 부르는 쪽이 보장해야 한다.
//   - 설계의 통로 허가·실행 허용 검사(최종 게이트)는 아직 없다. Goal을 받으면 바로 움직인다.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <ts_interfaces/action/dock_at_pose.hpp>

using DockAtPose = ts_interfaces::action::DockAtPose;
using GoalHandle = rclcpp_action::ServerGoalHandle<DockAtPose>;

namespace
{
double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

// 크기를 [low, high]로 제한하고 부호는 유지한다.
double clampMagnitude(double value, double low, double high)
{
  const double magnitude = std::clamp(std::fabs(value), low, high);
  return value < 0.0 ? -magnitude : magnitude;
}

struct Vec
{
  double x, y;
};

// 평면 위의 자세와 그 합성·역.
struct Pose2
{
  double x, y, yaw;
};

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  return {a.x + std::cos(a.yaw) * b.x - std::sin(a.yaw) * b.y,
    a.y + std::sin(a.yaw) * b.x + std::cos(a.yaw) * b.y, wrapAngle(a.yaw + b.yaw)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), -a.yaw};
}

// 정차 기준선의 양 끝점(map).
struct Edge
{
  double ax, ay, bx, by;
};
}  // namespace

class PrecisionDockServer
{
public:
  explicit PrecisionDockServer(const rclcpp::Node::SharedPtr & node)
  : node_(node), log_(node->get_logger()), tf_buffer_(node->get_clock()),
    tf_listener_(tf_buffer_, node, false)
  {
    // 실행 중 매개변수 변경은 받지 않는다(시작할 때 읽은 값만 쓴다). 선언할 때는 막지 않는다
    param_cb_ = node_->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (node_->has_parameter(p.get_name())) {
            result.successful = false;
            result.reason = "정밀 정차 서버의 매개변수는 실행 중에 바꿀 수 없다: " + p.get_name();
          }
        }
        return result;
      });
    map_frame_ = param<std::string>("map_frame", "map");
    base_frame_ = param<std::string>("base_frame", "base_link");
    default_position_tolerance_ = param<double>("position_tolerance", 0.03);
    default_yaw_tolerance_ = param<double>("yaw_tolerance", 0.03);
    max_linear_ = param<double>("max_linear_speed", 0.20);
    min_linear_ = param<double>("min_linear_speed", 0.03);
    max_angular_ = param<double>("max_angular_speed", 0.50);
    min_angular_ = param<double>("min_angular_speed", 0.08);     // 이보다 작은 회전 명령은 차체가 거의 반응하지 않는다(개발 초깃값)
    linear_gain_ = param<double>("linear_gain", 0.8);
    heading_gain_ = param<double>("heading_gain", 1.5);
    cross_gain_ = param<double>("cross_gain", 2.5);               // 옆 오차 1 m당 접근선 쪽으로 트는 각의 탄젠트
    max_start_cross_ = param<double>("max_start_cross", 0.35);
    max_start_along_ = param<double>("max_start_along", 2.5);
    // 목표를 이만큼까지 지나쳐 있어도 받는다(후진으로 목표에 맞춘다). 도크에서 물러날 때 이 서버를 그대로 쓴다:
    // 정차 자세의 1.2 m 뒤를 목표로 주면 접근선을 따라 곧게 후진한다. 그래서 1.2 m보다 넉넉히 둔다.
    max_start_overshoot_ = param<double>("max_start_overshoot", 1.6);
    backoff_distance_ = param<double>("backoff_distance", 0.5);
    max_corrections_ = param<int>("max_corrections", 2);
    pose_max_age_ = param<double>("pose_max_age", 1.0);           // 위치 추정이 이보다 오래되면 쓰지 않는다(시뮬레이션 시간 초)
    timeout_ = param<double>("timeout", 120.0);                   // Goal 하나의 제한 시간(벽시계 초)

    // 차체로 바로 내지 않는다: 최종 구동 게이트(ts_executor/drive_gate)가 받아 cmd_vel로 내보낸다
    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_request", 10);
    scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
      param<std::string>("scan_topic", "sensors/lidar2d_0/scan"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        scan_ = msg;
      });
    server_ = rclcpp_action::create_server<DockAtPose>(
      node_, "dock_at_pose",
      [this](const rclcpp_action::GoalUUID &, DockAtPose::Goal::ConstSharedPtr goal) {
        return handleGoal(*goal);
      },
      [this](const std::shared_ptr<GoalHandle>) {
        RCLCPP_INFO(log_, "취소 요청을 받았다 — 멈춘다");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        if (worker_.joinable()) {
          worker_.join();          // 앞 Goal의 스레드는 이미 끝나 있다(busy_가 false일 때만 수락하므로)
        }
        worker_ = std::thread([this, handle] {execute(handle);});
      });
    RCLCPP_INFO(log_, "정밀 정차 액션 서버 준비됨: %s/dock_at_pose", node_->get_namespace());
  }

  ~PrecisionDockServer()
  {
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  enum class Phase {kApproach, kFinalYaw, kSettle, kBackoff};

  struct Errors
  {
    double along, cross, head;
  };

  template<typename T>
  T param(const std::string & name, const T & fallback)
  {
    if (!node_->has_parameter(name)) {
      node_->declare_parameter<T>(name, fallback);
    }
    return node_->get_parameter(name).get_value<T>();
  }

  rclcpp_action::GoalResponse handleGoal(const DockAtPose::Goal & goal)
  {
    const auto & p = goal.target_pose.pose;
    if (goal.target_pose.header.frame_id != map_frame_) {
      RCLCPP_ERROR(log_, "Goal 거절: target_pose의 좌표계가 %s가 아니다: '%s'", map_frame_.c_str(),
        goal.target_pose.header.frame_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    const double q_norm = std::sqrt(p.orientation.x * p.orientation.x + p.orientation.y * p.orientation.y +
        p.orientation.z * p.orientation.z + p.orientation.w * p.orientation.w);
    if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) || !(std::fabs(q_norm - 1.0) < 0.01)) {
      RCLCPP_ERROR(log_, "Goal 거절: target_pose의 위치가 유한하지 않거나 방향(쿼터니언)이 비어 있다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!goal.reference_edge.empty()) {
      const auto & e = goal.reference_edge;
      if (e.size() != 2 || !std::isfinite(e[0].x + e[0].y + e[1].x + e[1].y) ||
        std::hypot(e[1].x - e[0].x, e[1].y - e[0].y) < 0.5)
      {
        RCLCPP_ERROR(log_, "Goal 거절: reference_edge는 0.5 m 이상 떨어진 유한한 점 2개여야 한다");
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    if (goal.position_tolerance_m < 0.0f || goal.yaw_tolerance_rad < 0.0f) {
      RCLCPP_ERROR(log_, "Goal 거절: 허용 오차가 음수다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (busy_.exchange(true)) {
      RCLCPP_ERROR(log_, "Goal 거절: 다른 Goal을 수행 중이다");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  static Pose2 toPose2(const geometry_msgs::msg::TransformStamped & tf)
  {
    return {tf.transform.translation.x, tf.transform.translation.y, tf2::getYaw(tf.transform.rotation)};
  }

  // 위치 추정(map→base_link)의 가장 최근 값. 없거나 오래됐으면 비어 있다.
  std::optional<Pose2> estimatedPose()
  {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    const double age = (node_->now() - rclcpp::Time(tf.header.stamp, node_->get_clock()->get_clock_type())).seconds();
    if (age > pose_max_age_) {
      return std::nullopt;
    }
    return toPose2(tf);
  }

  // 라이다 스캔에서 정차 기준선(곧은 수직면)을 찾아, 그 면에 대한 차체 자세를 map 좌표로 돌려준다.
  //   prior         지금 믿고 있는 차체 자세(map). 기준선이 스캔의 어디쯤 보일지 정하는 데만 쓴다(오차 0.4 m까지 허용).
  //   allow_partial 면의 끝(모서리)이 하나도 안 보일 때, 면을 따라가는 방향의 위치만 prior에서 가져와도 되는지.
  // 면까지의 거리와 방향은 직선 맞춤에서, 면을 따라가는 방향의 위치는 보이는 모서리에서 얻는다.
  // 모서리는 "그 바깥쪽 광선들이 면보다 확실히 먼 곳을 본다"일 때만 인정한다. 다른 물체에 가려 끊긴 곳이나
  // 라이다 시야 끝에서 끊긴 곳은 모서리가 아니다.
  std::optional<Pose2> measureEdge(
    const sensor_msgs::msg::LaserScan & scan, const Edge & edge, const Pose2 & prior, bool allow_partial)
  {
    if (!laser_in_base_) {
      try {
        laser_in_base_ = toPose2(tf_buffer_.lookupTransform(base_frame_, scan.header.frame_id, tf2::TimePointZero));
      } catch (const tf2::TransformException &) {
        return std::nullopt;
      }
    }
    const Pose2 laser = *laser_in_base_;
    const Pose2 map_in_base = inverse(prior);
    const auto to_base = [&](double x, double y) {
        return Vec{map_in_base.x + std::cos(map_in_base.yaw) * x - std::sin(map_in_base.yaw) * y,
                 map_in_base.y + std::sin(map_in_base.yaw) * x + std::cos(map_in_base.yaw) * y};
      };
    const Vec a = to_base(edge.ax, edge.ay), b = to_base(edge.bx, edge.by);
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    const Vec pu{(b.x - a.x) / length, (b.y - a.y) / length};       // prior가 예상하는 면의 방향(A→B)

    // 1) 예상 위치 근처의 점만 고른다(차체 기준 좌표)
    struct Point {double x, y; int index;};
    std::vector<Point> candidates;
    const int n = static_cast<int>(scan.ranges.size());
    const auto ray = [&](int i) {
        const double angle = laser.yaw + scan.angle_min + i * scan.angle_increment;
        return Vec{std::cos(angle), std::sin(angle)};
      };
    for (int i = 0; i < n; ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
        continue;
      }
      const Vec d = ray(i);
      const Point p{laser.x + r * d.x, laser.y + r * d.y, i};
      const double along = (p.x - a.x) * pu.x + (p.y - a.y) * pu.y;
      const double off = -(p.x - a.x) * pu.y + (p.y - a.y) * pu.x;
      if (std::fabs(off) < 0.40 && along > -0.40 && along < length + 0.40) {
        candidates.push_back(p);
      }
    }
    const int m = static_cast<int>(candidates.size());
    if (m < kMinEdgePoints) {
      return std::nullopt;
    }

    // 2) 점 두 개로 만든 직선 후보들 가운데 가까운 점(2 cm 이내)이 가장 많은 것을 고른다.
    //    옆 로봇의 차체처럼 면이 아닌 점이 섞여 있어도 면만 남는다. 뽑는 순서는 고정이라 결과가 재현된다.
    int best_count = 0;
    Vec best_point{0, 0}, best_dir{1, 0};
    for (int k = 0; k < 80; ++k) {
      const Point & p = candidates[(k * 37) % m];
      const Point & q = candidates[((k * 37) % m + m / 2 + k * 11) % m];
      const double len = std::hypot(q.x - p.x, q.y - p.y);
      if (len < 0.20) {
        continue;
      }
      const Vec dir{(q.x - p.x) / len, (q.y - p.y) / len};
      if (std::fabs(dir.x * pu.x + dir.y * pu.y) < 0.94) {       // 예상 방향과 20도 넘게 다르면 버린다
        continue;
      }
      int count = 0;
      for (const auto & c : candidates) {
        count += std::fabs(-(c.x - p.x) * dir.y + (c.y - p.y) * dir.x) < 0.02;
      }
      if (count > best_count) {
        best_count = count;
        best_point = {p.x, p.y};
        best_dir = dir;
      }
    }
    if (best_count < kMinEdgePoints) {
      return std::nullopt;
    }

    // 3) 고른 점들로 직선을 다시 맞춘다(주성분). 한 번 더 걸러서 맞춘다.
    Vec center = best_point, u = best_dir;
    std::vector<Point> inliers;
    for (int pass = 0; pass < 2; ++pass) {
      inliers.clear();
      for (const auto & c : candidates) {
        if (std::fabs(-(c.x - center.x) * u.y + (c.y - center.y) * u.x) < 0.02) {
          inliers.push_back(c);
        }
      }
      if (static_cast<int>(inliers.size()) < kMinEdgePoints) {
        return std::nullopt;
      }
      double mx = 0, my = 0;
      for (const auto & p : inliers) {
        mx += p.x;
        my += p.y;
      }
      mx /= inliers.size();
      my /= inliers.size();
      double sxx = 0, sxy = 0, syy = 0;
      for (const auto & p : inliers) {
        sxx += (p.x - mx) * (p.x - mx);
        sxy += (p.x - mx) * (p.y - my);
        syy += (p.y - my) * (p.y - my);
      }
      const double angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
      center = {mx, my};
      u = {std::cos(angle), std::sin(angle)};
      if (u.x * pu.x + u.y * pu.y < 0.0) {
        u = {-u.x, -u.y};                      // 방향은 항상 A→B
      }
    }
    const Vec normal{-u.y, u.x};
    const auto along_of = [&](double x, double y) {return (x - center.x) * u.x + (y - center.y) * u.y;};

    // 4) 스캔 순서로 양 끝 점을 찾고, 각각이 진짜 모서리인지 본다
    const auto [first, last] = std::minmax_element(inliers.begin(), inliers.end(),
        [](const Point & p, const Point & q) {return p.index < q.index;});
    if (std::fabs(along_of(last->x, last->y) - along_of(first->x, first->y)) < 0.40) {
      return std::nullopt;                     // 보이는 면이 너무 짧다
    }
    // 끝 점 바깥쪽 광선 3개가 모두 면을 지나쳐 더 먼 곳을 보면 모서리다. 모서리 위치는 끝 점과
    // 첫 바깥 광선이 면의 연장선과 만나는 점 사이에 있으므로 그 가운데로 잡는다(광선 간격의 절반 이내 오차).
    const auto corner = [&](const Point & end, int step) -> std::optional<double> {
        const double end_along = along_of(end.x, end.y);
        double estimate = end_along;
        for (int k = 1; k <= 3; ++k) {
          const int i = end.index + step * k;
          if (i < 0 || i >= n) {
            return std::nullopt;               // 시야 끝이라 알 수 없다
          }
          const Vec d = ray(i);
          const double denominator = d.x * normal.x + d.y * normal.y;
          if (std::fabs(denominator) < 1e-6) {
            continue;                          // 면과 나란한 광선은 면에 닿지 않는다
          }
          const double t = ((center.x - laser.x) * normal.x + (center.y - laser.y) * normal.y) / denominator;
          if (t <= 0.0) {
            continue;
          }
          const double r = scan.ranges[i];
          if (std::isfinite(r) && r < t + 0.15) {
            return std::nullopt;               // 면 위이거나 더 가까운 물체에 가렸다
          }
          if (k == 1) {
            const double beyond = along_of(laser.x + t * d.x, laser.y + t * d.y);
            estimate = end_along + std::clamp(0.5 * (beyond - end_along), -0.03, 0.03);
          }
        }
        return estimate;
      };
    const auto first_corner = corner(*first, -1);
    const auto last_corner = corner(*last, +1);
    const bool first_is_a = along_of(first->x, first->y) < along_of(last->x, last->y);
    const auto corner_a = first_is_a ? first_corner : last_corner;
    const auto corner_b = first_is_a ? last_corner : first_corner;

    // 5) 면 기준 좌표(원점 A, x축 A→B)에서의 차체 자세
    const double robot_along = along_of(0.0, 0.0);
    const double prior_xs = -a.x * pu.x - a.y * pu.y;
    std::vector<double> xs_candidates;
    if (corner_a && std::fabs(robot_along - *corner_a - prior_xs) < 0.5) {
      xs_candidates.push_back(robot_along - *corner_a);
    }
    if (corner_b && std::fabs(robot_along - *corner_b + length - prior_xs) < 0.5) {
      xs_candidates.push_back(robot_along - *corner_b + length);
    }
    double xs;
    if (xs_candidates.size() == 2) {
      if (std::fabs(xs_candidates[0] - xs_candidates[1]) > 0.10) {
        return std::nullopt;                   // 두 모서리가 서로 맞지 않는다(면 길이가 등록값과 다르게 보인다)
      }
      xs = 0.5 * (xs_candidates[0] + xs_candidates[1]);
    } else if (xs_candidates.size() == 1) {
      xs = xs_candidates[0];
    } else if (allow_partial) {
      xs = prior_xs;
    } else {
      return std::nullopt;
    }
    const double ys = -center.x * normal.x - center.y * normal.y;
    const double yaw_in_edge = -std::atan2(u.y, u.x);
    const Pose2 edge_in_map{edge.ax, edge.ay, std::atan2(edge.by - edge.ay, edge.bx - edge.ax)};
    return compose(edge_in_map, Pose2{xs, ys, yaw_in_edge});
  }

  // 지금의 차체 자세(map). 기준선이 있으면 라이다 측정으로 위치 추정을 바로잡은 값이다.
  // 라이다 스캔 하나를 받을 때마다 "측정한 자세"와 "그 순간의 위치 추정"의 차이(보정)를 갱신하고,
  // 스캔 사이에는 그 보정을 최신 위치 추정에 적용한다(주행 기록이 스캔 사이의 움직임을 채운다).
  std::optional<Pose2> currentPose()
  {
    const auto estimated = estimatedPose();
    if (!estimated || !edge_) {
      return estimated;
    }
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = scan_;
    }
    if (scan && rclcpp::Time(scan->header.stamp) != last_scan_stamp_) {
      last_scan_stamp_ = scan->header.stamp;
      Pose2 at_scan = *estimated;              // 스캔 시각의 위치 추정(못 구하면 최신 값)
      try {
        at_scan = toPose2(tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2_ros::fromMsg(scan->header.stamp)));
      } catch (const tf2::TransformException &) {
      }
      const Pose2 prior = correction_ ? compose(*correction_, at_scan) : at_scan;
      if (const auto measured = measureEdge(*scan, *edge_, prior, correction_.has_value())) {
        correction_ = compose(*measured, inverse(at_scan));
        correction_time_ = std::chrono::steady_clock::now();
      }
    }
    if (!correction_ || std::chrono::steady_clock::now() - correction_time_ > std::chrono::seconds(3)) {
      return std::nullopt;                     // 기준선을 한 번도 못 봤거나 3초 넘게 놓쳤다
    }
    return compose(*correction_, *estimated);
  }

  // 접근선 기준 오차. 차체 자세를 알 수 없으면 비어 있다.
  std::optional<Errors> errors(double tx, double ty, double tyaw)
  {
    const auto pose = currentPose();
    if (!pose) {
      return std::nullopt;
    }
    const double dx = tx - pose->x;
    const double dy = ty - pose->y;
    Errors e;
    e.along = dx * std::cos(tyaw) + dy * std::sin(tyaw);
    e.cross = -(-dx * std::sin(tyaw) + dy * std::cos(tyaw));    // 목표가 오른쪽에 있으면 차체는 접근선의 왼쪽
    e.head = wrapAngle(pose->yaw - tyaw);
    return e;
  }

  void command(double linear, double angular)
  {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = base_frame_;
    msg.twist.linear.x = linear;
    msg.twist.angular.z = angular;
    cmd_pub_->publish(msg);
  }

  void stop()
  {
    for (int i = 0; i < 5; ++i) {
      command(0.0, 0.0);
      rclcpp::sleep_for(std::chrono::milliseconds(40));
    }
  }

  void execute(const std::shared_ptr<GoalHandle> handle)
  {
    const auto goal = handle->get_goal();
    const double tx = goal->target_pose.pose.position.x;
    const double ty = goal->target_pose.pose.position.y;
    const double tyaw = tf2::getYaw(goal->target_pose.pose.orientation);
    const double position_tolerance =
      goal->position_tolerance_m > 0.0f ? goal->position_tolerance_m : default_position_tolerance_;
    const double yaw_tolerance = goal->yaw_tolerance_rad > 0.0f ? goal->yaw_tolerance_rad : default_yaw_tolerance_;
    // 제어가 멈추는 문턱은 판정 허용 오차보다 좁게 잡는다(멈춘 뒤 조금 더 밀리는 만큼의 여유).
    const double along_stop = 0.5 * position_tolerance;
    const double yaw_stop = 0.6 * yaw_tolerance;
    edge_.reset();
    correction_.reset();
    if (goal->reference_edge.size() == 2) {
      const auto & r = goal->reference_edge;
      edge_ = Edge{r[0].x, r[0].y, r[1].x, r[1].y};
    }
    RCLCPP_INFO(log_, "Goal 시작: 지점 '%s', 목표 (%.3f, %.3f, %.3f rad), 허용 오차 %.3f m / %.3f rad, 위치 기준: %s",
      goal->location_id.c_str(), tx, ty, tyaw, position_tolerance, yaw_tolerance,
      edge_ ? "라이다로 본 정차 기준선" : "위치 추정(map→base_link)");

    auto result = std::make_shared<DockAtPose::Result>();
    result->status = DockAtPose::Result::STATUS_FAILED;
    result->error_code = DockAtPose::Result::ERROR_NONE;
    Errors last{NAN, NAN, NAN};
    uint32_t corrections = 0;
    const auto fill = [&] {
        result->along_error_m = static_cast<float>(last.along);
        result->cross_error_m = static_cast<float>(last.cross);
        result->yaw_error_rad = static_cast<float>(last.head);
        result->correction_count = corrections;
      };
    const auto fail = [&](uint16_t code, const std::string & message) {
        stop();
        result->status = DockAtPose::Result::STATUS_FAILED;
        result->error_code = code;
        result->message = message;
        fill();
        busy_ = false;
        handle->abort(result);
        RCLCPP_ERROR(log_, "Goal 실패: %s", message.c_str());
      };

    // 시작 조건: 위치 추정이 있고, 접근선 가까이에서 목표를 바라보는 쪽에 있어야 한다. 아니면 움직이지 않는다.
    std::optional<Errors> e;
    for (int i = 0; i < 100 && rclcpp::ok() && !(e = errors(tx, ty, tyaw)); ++i) {
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    if (!e) {
      if (edge_ && estimatedPose()) {
        fail(DockAtPose::Result::ERROR_NO_REFERENCE, "정차 기준선을 5초 안에 라이다에서 찾지 못했다");
      } else {
        fail(DockAtPose::Result::ERROR_NO_POSE, "위치 추정(map→base_link)을 5초 안에 받지 못했다");
      }
      return;
    }
    last = *e;
    if (const auto estimated = estimatedPose(); edge_ && correction_ && estimated) {
      const Pose2 corrected = compose(*correction_, *estimated);
      RCLCPP_INFO(log_, "기준선 측정과 위치 추정의 차이: 위치 %.3f m, 방향 %+.3f rad (이만큼 위치 추정을 바로잡아 쓴다)",
        std::hypot(corrected.x - estimated->x, corrected.y - estimated->y), wrapAngle(corrected.yaw - estimated->yaw));
    }
    if (std::fabs(e->cross) > max_start_cross_ || e->along > max_start_along_ || e->along < -max_start_overshoot_) {
      char text[200];
      std::snprintf(text, sizeof(text), "시작 위치가 접근 범위 밖이다 (남은 거리 %.2f m, 옆 %.2f m)", e->along, e->cross);
      fail(DockAtPose::Result::ERROR_BAD_START, text);
      return;
    }

    Phase phase = Phase::kApproach;
    bool aligning = false;
    int pose_misses = 0;
    auto settle_since = std::chrono::steady_clock::now();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_);
    auto feedback = std::make_shared<DockAtPose::Feedback>();
    std::string label;
    int cycle = 0;

    while (rclcpp::ok()) {
      rclcpp::sleep_for(std::chrono::milliseconds(50));
      if (handle->is_canceling()) {
        stop();
        result->status = DockAtPose::Result::STATUS_CANCELED;
        result->message = "취소 요청으로 멈췄다";
        fill();
        busy_ = false;
        handle->canceled(result);
        RCLCPP_WARN(log_, "Goal 취소됨");
        return;
      }
      if (std::chrono::steady_clock::now() > deadline) {
        fail(DockAtPose::Result::ERROR_TIMEOUT, "제한 시간 안에 정차하지 못했다");
        return;
      }
      e = errors(tx, ty, tyaw);
      if (!e) {
        command(0.0, 0.0);                       // 위치를 모르는 동안은 움직이지 않는다
        if (++pose_misses > 40) {
          fail(DockAtPose::Result::ERROR_NO_POSE, "정차 중 위치 추정이 2초 넘게 끊겼다");
          return;
        }
        continue;
      }
      pose_misses = 0;
      last = *e;

      switch (phase) {
        case Phase::kApproach:
        case Phase::kBackoff: {
            // d: 이 단계에서 접근선을 따라 더 가야 할 거리(양수 = 전진). 물러나기는 목표 뒤 backoff_distance가 목적지다.
            const bool backoff = phase == Phase::kBackoff;
            const double d = e->along - (backoff ? backoff_distance_ : 0.0);
            if (std::fabs(d) < (backoff ? 0.05 : along_stop)) {
              command(0.0, 0.0);
              aligning = false;
              phase = backoff ? Phase::kApproach : Phase::kFinalYaw;
              break;
            }
            const double direction = d >= 0.0 ? 1.0 : -1.0;
            // 접근선 쪽으로 트는 각. 후진할 때는 반대로 틀어야 옆 오차가 줄어든다.
            // 목표 바로 앞에서는 방향을 접근선에 나란히 맞추는 쪽으로 줄여 간다(막판에 차체가 틀어진 채 멈추지 않게).
            double desired = -direction * std::atan(cross_gain_ * e->cross);
            desired = std::clamp(desired, -0.5, 0.5);
            if (!backoff) {
              desired *= std::min(1.0, std::fabs(d) / 0.15);
            }
            const double heading_error = wrapAngle(desired - e->head);
            if (std::fabs(heading_error) > 0.30) {
              aligning = true;
            } else if (std::fabs(heading_error) < 0.08) {
              aligning = false;
            }
            if (aligning) {
              label = "ALIGN";
              command(0.0, clampMagnitude(heading_gain_ * heading_error, min_angular_, max_angular_));
            } else {
              label = backoff ? "BACKOFF" : "APPROACH";
              command(direction * std::clamp(linear_gain_ * std::fabs(d), min_linear_, max_linear_),
                std::clamp(heading_gain_ * heading_error, -max_angular_, max_angular_));
            }
            break;
          }
        case Phase::kFinalYaw:
          label = "FINAL_YAW";
          if (std::fabs(e->head) < yaw_stop) {
            command(0.0, 0.0);
            phase = Phase::kSettle;
            settle_since = std::chrono::steady_clock::now();
          } else {
            command(0.0, clampMagnitude(-heading_gain_ * e->head, min_angular_, max_angular_));
          }
          break;
        case Phase::kSettle: {
            label = "SETTLE";
            command(0.0, 0.0);
            if (std::chrono::steady_clock::now() - settle_since < std::chrono::milliseconds(1500)) {
              break;
            }
            const bool along_ok = std::fabs(e->along) <= position_tolerance;
            const bool cross_ok = std::fabs(e->cross) <= position_tolerance;
            const bool yaw_ok = std::fabs(e->head) <= yaw_tolerance;
            RCLCPP_INFO(log_, "멈춘 뒤 오차: 접근선 방향 %+.3f m, 옆 %+.3f m, 방향 %+.3f rad", e->along, e->cross,
              e->head);
            if (along_ok && cross_ok && yaw_ok) {
              stop();
              result->status = DockAtPose::Result::STATUS_SUCCEEDED;
              fill();
              busy_ = false;
              handle->succeed(result);
              RCLCPP_INFO(log_, "Goal 완료 (물러나 다시 들어온 횟수 %u)", corrections);
              return;
            }
            if (!cross_ok) {
              if (static_cast<int>(corrections) >= max_corrections_) {
                fail(DockAtPose::Result::ERROR_TOLERANCE, "보정 횟수 안에 옆 방향 허용 오차로 들어오지 못했다");
                return;
              }
              ++corrections;
              RCLCPP_WARN(log_, "옆 방향 오차가 남아 뒤로 물러났다가 다시 들어간다 (%u/%d)", corrections, max_corrections_);
              phase = Phase::kBackoff;
            } else {
              phase = along_ok ? Phase::kFinalYaw : Phase::kApproach;
            }
            break;
          }
      }

      if (++cycle % 4 == 0) {                    // 피드백은 5 Hz
        feedback->phase = label;
        feedback->along_error_m = static_cast<float>(e->along);
        feedback->cross_error_m = static_cast<float>(e->cross);
        feedback->yaw_error_rad = static_cast<float>(e->head);
        handle->publish_feedback(feedback);
      }
    }
    stop();
    busy_ = false;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Logger log_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp_action::Server<DockAtPose>::SharedPtr server_;
  static constexpr int kMinEdgePoints = 15;      // 기준선으로 인정하는 최소 점 수
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Time last_scan_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<Pose2> laser_in_base_;           // 차체 기준 라이다 자세(고정)
  std::optional<Edge> edge_;                     // 수행 중인 Goal의 정차 기준선
  std::optional<Pose2> correction_;              // 위치 추정을 라이다 측정에 맞추는 보정(map←map)
  std::chrono::steady_clock::time_point correction_time_;
  std::atomic<bool> busy_{false};
  std::thread worker_;
  std::string map_frame_, base_frame_;
  double default_position_tolerance_, default_yaw_tolerance_;
  double max_linear_, min_linear_, max_angular_, min_angular_;
  double linear_gain_, heading_gain_, cross_gain_;
  double max_start_cross_, max_start_along_, max_start_overshoot_, backoff_distance_;
  double pose_max_age_, timeout_;
  int max_corrections_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("precision_dock_server");
  PrecisionDockServer server(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
