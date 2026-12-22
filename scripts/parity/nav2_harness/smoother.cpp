// Records what Nav2's velocity smoother answers to a fixed sequence of
// requests, as test data for `control::velocity_smoother`.
//
//   nav2_smoother > crates/rust_robotics_control/tests/fixtures/nav2_velocity_smoother.csv
//
// The node's timer never runs; its callback is called once per request.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav2_velocity_smoother/velocity_smoother.hpp"
#include "rclcpp/rclcpp.hpp"

using geometry_msgs::msg::Twist;

class Smoother : public nav2_velocity_smoother::VelocitySmoother
{
public:
  using VelocitySmoother::VelocitySmoother;
  void start()
  {
    on_configure(get_current_state());
    on_activate(get_current_state());
  }
  void step(double v, double w)
  {
    auto m = std::make_shared<Twist>();
    m->linear.x = v;
    m->angular.z = w;
    inputCommandCallback(m);
    smootherTimer();
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  using Values = std::vector<double>;
  const std::vector<std::vector<rclcpp::Parameter>> configs = {
    {{"max_velocity", Values{0.5, 0.0, 2.0}}, {"min_velocity", Values{-0.5, 0.0, -2.0}},
      {"max_accel", Values{2.5, 0.0, 3.2}}, {"max_decel", Values{-2.5, 0.0, -3.2}}},
    {{"max_velocity", Values{0.5, 0.0, 1.5}}, {"min_velocity", Values{-0.2, 0.0, -1.5}},
      {"max_accel", Values{1.0, 0.0, 2.0}}, {"max_decel", Values{-2.5, 0.0, -4.0}},
      {"deadband_velocity", Values{0.03, 0.0, 0.05}}, {"scale_velocities", true}},
  };
  std::printf("# configuration, requested linear and angular, Nav2's linear and angular\n");
  for (size_t c = 0; c < configs.size(); ++c) {
    auto options = rclcpp::NodeOptions();
    auto parameters = configs[c];
    parameters.emplace_back("smoothing_frequency", 20.0);
    parameters.emplace_back("feedback", "OPEN_LOOP");
    parameters.emplace_back("velocity_timeout", 100.0);
    options.parameter_overrides(parameters);
    auto smoother = std::make_shared<Smoother>(options);
    smoother->start();
    auto listener = std::make_shared<rclcpp::Node>("listener" + std::to_string(c));
    std::optional<Twist> answer;
    auto subscription = listener->create_subscription<Twist>(
      "cmd_vel_smoothed", 10, [&](const Twist & m) {answer = m;});
    while (subscription->get_publisher_count() == 0) {
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
    rclcpp::sleep_for(std::chrono::milliseconds(300));
    for (int k = 0; k < 200; ++k) {
      // A new request every half second, beyond the limits at times; every
      // fifth is a stop.
      const int n = k / 10;
      const double v = n % 5 == 4 ? 0.0 : 0.7 * std::sin(2.3 * n + 0.5);
      const double w = n % 5 == 4 ? 0.0 : 2.4 * std::cos(1.7 * n);
      answer.reset();
      smoother->step(v, w);
      for (int i = 0; i < 200 && !answer; ++i) {
        rclcpp::spin_some(listener);
        rclcpp::sleep_for(std::chrono::milliseconds(1));
      }
      if (!answer) {
        std::fprintf(stderr, "no answer to request %d of configuration %zu\n", k, c);
        return 1;
      }
      std::printf("%zu,%.17g,%.17g,%.17g,%.17g\n", c, v, w, answer->linear.x, answer->angular.z);
    }
  }
  std::fflush(stdout);
  std::_Exit(0);
}
