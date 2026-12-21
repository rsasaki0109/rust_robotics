// Runs Nav2's planner and controller plugins as libraries, in lockstep with
// a deterministic simulator, on scenarios written by
// `parity_benchmark export`. No servers, topics or wall-clock control loop:
// the timings are of createPlan() / computeVelocityCommands() alone.
//
//   nav2_harness DIR (planners|RPP|MPPI) --ros-args --params-file params.yaml
//
// The simulator must stay identical to `simulate` in
// crates/rust_robotics/examples/parity_support/control.rs.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using json = nlohmann::json;
using Costmap = nav2_costmap_2d::Costmap2DROS;
using Clock = std::chrono::steady_clock;

struct Pose { double x, y, yaw; };

// Position tolerance only: the scenarios do not ask for a final heading.
class PositionGoalChecker : public nav2_core::GoalChecker
{
public:
  explicit PositionGoalChecker(double tolerance) : tolerance_(tolerance) {}
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<Costmap>) override {}
  void reset() override {}
  bool isGoalReached(
    const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b,
    const geometry_msgs::msg::Twist &) override
  {
    return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y) <= tolerance_;
  }
  bool getTolerances(geometry_msgs::msg::Pose & p, geometry_msgs::msg::Twist & v) override
  {
    const double lowest = std::numeric_limits<double>::lowest();
    p.position.x = p.position.y = tolerance_;
    p.position.z = lowest;
    p.orientation.z = std::sin(M_PI / 2);  // any heading
    p.orientation.w = std::cos(M_PI / 2);
    v.linear.x = v.linear.y = v.linear.z = lowest;
    v.angular.x = v.angular.y = v.angular.z = lowest;
    return true;
  }

private:
  double tolerance_;
};

static geometry_msgs::msg::PoseStamped stamped(const Pose & p, const rclcpp::Time & t)
{
  geometry_msgs::msg::PoseStamped m;
  m.header.frame_id = "map";
  m.header.stamp = t;
  m.pose.position.x = p.x;
  m.pose.position.y = p.y;
  m.pose.orientation.z = std::sin(p.yaw / 2);
  m.pose.orientation.w = std::cos(p.yaw / 2);
  return m;
}

struct Map { unsigned w, h; std::vector<bool> occupied; };  // row 0 at y = 0

static Map read_pgm(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  std::string magic;
  unsigned w = 0, h = 0, max = 0;
  f >> magic >> w >> h >> max;
  f.get();
  Map map{w, h, std::vector<bool>(w * h)};
  for (unsigned row = 0; row < h; ++row) {
    for (unsigned x = 0; x < w; ++x) {
      map.occupied[(h - 1 - row) * w + x] = f.get() < 128;
    }
  }
  if (!f) {throw std::runtime_error("cannot read " + path);}
  return map;
}

// Lethal cells from the map and the scenario's boxes [x0, y0, x1, y1), then
// Nav2's own inflation layer.
static void fill(Costmap & ros, const Map & map, const json & boxes)
{
  auto * costmap = ros.getCostmap();
  for (unsigned y = 0; y < map.h; ++y) {
    for (unsigned x = 0; x < map.w; ++x) {
      costmap->setCost(
        x, y, map.occupied[y * map.w + x] ? nav2_costmap_2d::LETHAL_OBSTACLE :
        nav2_costmap_2d::FREE_SPACE);
    }
  }
  for (const auto & b : boxes) {
    for (unsigned y = b[1]; y < b[3].get<unsigned>(); ++y) {
      for (unsigned x = b[0]; x < b[2].get<unsigned>(); ++x) {
        costmap->setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  for (auto & layer : *ros.getLayeredCostmap()->getPlugins()) {
    double x0 = 0, y0 = 0, x1 = map.w * 0.05, y1 = map.h * 0.05;
    layer->updateBounds(0, 0, 0, &x0, &y0, &x1, &y1);
    layer->updateCosts(*costmap, 0, 0, map.w, map.h);
  }
}

static std::shared_ptr<Costmap> make_costmap(const std::string & name, const Map & map)
{
  auto ros = std::make_shared<Costmap>(name, "/", name, false);
  ros->configure();
  ros->getLayeredCostmap()->resizeMap(map.w, map.h, 0.05, 0.0, 0.0);
  return ros;
}

static double millis(Clock::time_point t)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

static void write(const std::string & path, const std::string & name, const char * key, json results)
{
  std::ofstream(path) << json{{"kind", "nav2"}, {key, name}, {"results", results}};
  std::cout << "wrote " << path << std::endl;
}

static void run_planners(
  const std::string & dir, rclcpp_lifecycle::LifecycleNode::SharedPtr node, const Map & map)
{
  json problems = json::parse(std::ifstream(dir + "/nav2/problems.json"));
  auto costmap = make_costmap("global_costmap", map);
  fill(*costmap, map, json::array());
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  const std::vector<std::array<std::string, 3>> plugins = {
    {"Smac2D", "nav2_smac_planner::SmacPlanner2D", "Nav2 SmacPlanner2D (library call)"},
    {"NavFn", "nav2_navfn_planner::NavfnPlanner", "Nav2 NavfnPlanner A* (library call)"}};
  for (const auto & [id, type, title] : plugins) {
    auto planner = loader.createSharedInstance(type);
    planner->configure(node, id, costmap->getTfBuffer(), costmap);
    planner->activate();
    json results = json::array();
    for (const auto & p : problems["problems"]) {
      json entry = {{"id", p["id"]}, {"success", false}, {"planning_time_ms", json::array()}};
      try {
        nav_msgs::msg::Path path;
        for (int r = 0; r < problems.value("repeats", 5); ++r) {
          auto start = stamped({p["start"][0], p["start"][1], 0}, node->now());
          auto goal = stamped({p["goal"][0], p["goal"][1], 0}, node->now());
          auto t = Clock::now();
          path = planner->createPlan(start, goal, [] {return false;});
          entry["planning_time_ms"].push_back(millis(t));
        }
        entry["path"] = json::array();
        for (const auto & q : path.poses) {
          entry["path"].push_back({q.pose.position.x, q.pose.position.y});
        }
        entry["success"] = path.poses.size() >= 2;
      } catch (const std::exception & e) {
        entry["error"] = e.what();
      }
      results.push_back(entry);
    }
    write(dir + "/nav2/results_nav2_" + id + "_library.json", title, "planner", results);
    planner->deactivate();
    planner->cleanup();
  }
}

static void run_controller(
  const std::string & dir, const std::string & id,
  rclcpp_lifecycle::LifecycleNode::SharedPtr node, const Map & map)
{
  json spec = json::parse(std::ifstream(dir + "/nav2_control/scenarios.json"));
  const double dt = spec["dt"], tolerance = spec["goal_tolerance"];
  const double max_ax = spec["max_linear_accel"], max_aw = spec["max_angular_accel"];
  const int costmap_period = spec["costmap_period"];
  auto costmap = make_costmap("local_costmap", map);
  auto tf = costmap->getTfBuffer();
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto controller = loader.createSharedInstance(
    id == "RPP" ? "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController" :
    "nav2_mppi_controller::MPPIController");
  PositionGoalChecker checker(tolerance);

  auto set_tf = [&](const Pose & p) {
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = "map";
      t.header.stamp = node->now();
      t.child_frame_id = "base_link";
      t.transform.translation.x = p.x;
      t.transform.translation.y = p.y;
      t.transform.rotation.z = std::sin(p.yaw / 2);
      t.transform.rotation.w = std::cos(p.yaw / 2);
      tf->setTransform(t, "harness", true);
    };
  set_tf({0, 0, 0});
  controller->configure(node, id, tf, costmap);
  controller->activate();

  json results = json::array();
  for (const auto & s : spec["scenarios"]) {
    fill(*costmap, map, s["boxes"]);
    const double patience = s.value("blocked_patience", spec["blocked_patience"].get<double>());
    const json frames = s.value("frames", json::array());
    const json noise = s.value("disturbances", json::object());
    const json measurement = noise.value("measurement", json::array());
    const json gain = noise.value("gain", json{1.0, 1.0});
    std::deque<std::pair<double, double>> pending(noise.value("delay", 0), {0.0, 0.0});
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    const auto & pts = s["path"];
    for (size_t i = 0; i < pts.size(); ++i) {
      const size_t a = i + 1 < pts.size() ? i : i - 1;
      const double yaw = std::atan2(
        pts[a + 1][1].get<double>() - pts[a][1].get<double>(),
        pts[a + 1][0].get<double>() - pts[a][0].get<double>());
      path.poses.push_back(stamped({pts[i][0], pts[i][1], yaw}, rclcpp::Time(0, 0, RCL_ROS_TIME)));
      path.poses.back().header.stamp = path.header.stamp;
    }
    controller->reset();
    controller->setPlan(path);

    Pose pose{s["start"][0], s["start"][1], s["start"][2]};
    const Pose goal{pts.back()[0], pts.back()[1], 0};
    double v = 0, w = 0, blocked = 0;
    json states = json::array(), times = json::array();
    states.push_back({pose.x, pose.y, pose.yaw, v, w});
    std::string status = "timeout", error;
    const int steps = static_cast<int>(s["time_limit"].get<double>() / dt);
    for (int k = 0; k < steps; ++k) {
      if (std::hypot(pose.x - goal.x, pose.y - goal.y) <= tolerance) {
        status = "reached";
        break;
      }
      const size_t frame = k / costmap_period;
      if (k % costmap_period == 0 && frame < frames.size()) {
        fill(*costmap, map, frames[frame]);  // moving scenarios have no fixed boxes
      }
      double m[5] = {0, 0, 0, 0, 0};
      if (static_cast<size_t>(k) < measurement.size()) {
        for (int i = 0; i < 5; ++i) {m[i] = measurement[k][i];}
      }
      const Pose seen{pose.x + m[0], pose.y + m[1], pose.yaw + m[2]};
      set_tf(seen);
      geometry_msgs::msg::Twist twist;
      twist.linear.x = v + m[3];
      twist.angular.z = w + m[4];
      double cv = 0, cw = 0;
      auto t = Clock::now();
      try {
        auto cmd = controller->computeVelocityCommands(stamped(seen, node->now()), twist, &checker);
        times.push_back(millis(t));
        cv = cmd.twist.linear.x;
        cw = cmd.twist.angular.z;
        blocked = 0;
      } catch (const std::exception & e) {
        // controller_server publishes zero and gives up after
        // failure_tolerance seconds of consecutive failures.
        error = e.what();
        blocked += dt;
        if (blocked > patience) {
          status = "blocked";
          break;
        }
      }
      pending.emplace_back(cv, cw);
      cv = pending.front().first * gain[0].get<double>();
      cw = pending.front().second * gain[1].get<double>();
      pending.pop_front();
      v += std::clamp(cv - v, -max_ax * dt, max_ax * dt);
      w += std::clamp(cw - w, -max_aw * dt, max_aw * dt);
      if (std::abs(w) < 1e-9) {
        pose.x += v * std::cos(pose.yaw) * dt;
        pose.y += v * std::sin(pose.yaw) * dt;
      } else {
        const double yaw = pose.yaw + w * dt, r = v / w;
        pose.x += r * (std::sin(yaw) - std::sin(pose.yaw));
        pose.y -= r * (std::cos(yaw) - std::cos(pose.yaw));
        pose.yaw = yaw;
      }
      states.push_back({pose.x, pose.y, pose.yaw, v, w});
    }
    std::cout << id << " #" << s["id"] << " " << status << " " << error << std::endl;
    results.push_back(
      {{"id", s["id"]}, {"status", status}, {"states", states}, {"compute_ms", times}});
  }
  write(
    dir + "/nav2_control/results_nav2_" + id + ".json", "Nav2 " + id, "controller", results);
  controller->deactivate();
  controller->cleanup();
}

int main(int argc, char ** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() < 3) {
    std::cerr << "usage: nav2_harness DIR (planners|RPP|MPPI) --ros-args --params-file params.yaml\n";
    return 2;
  }
  const std::string dir = args[1], mode = args[2];
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("nav2_harness");
  node->declare_parameter("controller_frequency", 20.0);
  const Map map = read_pgm(dir + "/nav2/map.pgm");
  if (mode == "planners") {
    run_planners(dir, node, map);
  } else {
    run_controller(dir, mode, node, map);
  }
  std::cout.flush();
  std::_Exit(0);  // results are on disk; skip plugin teardown order issues
}
