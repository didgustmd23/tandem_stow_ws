// 시뮬레이션 시각(/clock) 줄이기.
//
// 가제보는 물리 한 걸음(0.003초)마다 시각을 내서 /clock이 초당 280번 안팎 나온다. 시뮬레이션 시각을 쓰는 노드는
// 모두(100개 넘게) 그때마다 깨어나, 쉬고 있는 파이썬 노드 하나가 CPU를 20%씩 쓰고 Nav2 제어 주기가 20 Hz에서
// 8 Hz로 떨어졌다. 이 노드는 다리(/clock_raw)를 받아 시뮬레이션 시각 기준 rate_hz(기본 100)까지만 /clock으로 낸다.
//
// 영향: 시각의 단위가 1/rate_hz초가 된다(100 Hz면 10 ms). Nav2(20 Hz)·위치 추정·주행 기록 필터에는 충분하다.
// 바퀴·팔 제어기(gz_ros2_control)는 가제보 안에서 가제보 시각을 쓰고, 센서 메시지의 시각 도장도 가제보가 찍으므로
// 이 노드와 무관하다. 시각이 되돌아가면(월드 재시작) 바로 낸다.
// 이 노드 자신은 시뮬레이션 시각을 쓰지 않는다(use_sim_time이 꺼져 있어야 한다).
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockThrottle : public rclcpp::Node
{
public:
  ClockThrottle()
  : Node("clock_throttle")
  {
    // 명령줄에서 rate_hz:=100처럼 정수로 줄 수도 있다: 형을 고정하지 않고 받아 실수로 쓴다
    rcl_interfaces::msg::ParameterDescriptor any_type;
    any_type.dynamic_typing = true;
    const auto value = declare_parameter("rate_hz", rclcpp::ParameterValue(100.0), any_type);
    const double rate = value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
      static_cast<double>(value.get<int64_t>()) : value.get<double>();
    period_ns_ = rate > 0.0 ? static_cast<int64_t>(1e9 / rate) : 0;
    // 받는 쪽(rclcpp TimeSource)은 best effort·마지막 1개로 구독한다. 신뢰성 있게 내도 서로 맞는다
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10));
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock_raw", rclcpp::QoS(10).best_effort(),
      [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
        const int64_t t = rclcpp::Time(msg->clock).nanoseconds();
        if (last_ns_ < 0 || t < last_ns_ || t - last_ns_ >= period_ns_) {
          last_ns_ = t;
          pub_->publish(*msg);
        }
      });
    RCLCPP_INFO(get_logger(), "/clock_raw → /clock, 시뮬레이션 시각 기준 %.0f Hz까지", rate);
  }

private:
  int64_t period_ns_{0}, last_ns_{-1};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottle>());
  rclcpp::shutdown();
  return 0;
}
