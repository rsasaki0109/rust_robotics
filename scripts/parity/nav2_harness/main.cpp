// Runs Nav2's planner and controller plugins as libraries, in lockstep with
// a deterministic simulator, on scenarios written by
// `parity_benchmark export`. No servers, topics or wall-clock control loop:
// the timings are of createPlan() / computeVelocityCommands() alone.
//
//   nav2_harness DIR (planners|RPP|MPPI|navigation|replay) --ros-args --params-file params.yaml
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
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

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

// The simulated base: limited acceleration, then an exact arc.
static void drive(
  Pose & pose, double & v, double & w, double cv, double cw, double max_ax, double max_aw,
  double dt)
{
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
      drive(pose, v, w, cv, cw, max_ax, max_aw, dt);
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

// ---- Whole stack: must stay identical to `run` in
// crates/rust_robotics/examples/parity_support/navigation.rs outside the
// stack itself.

using Points = std::vector<std::array<double, 2>>;

static double beam_noise(uint64_t k, uint64_t i)
{
  auto uniform = [](uint64_t n) {
      uint64_t z = (n + 1) * 0x9E3779B97F4A7C15ull;
      z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
      z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
      return static_cast<double>((z ^ (z >> 31)) >> 11) / static_cast<double>(1ull << 53);
    };
  const uint64_t n = 2 * (k * 360 + i);
  return std::sqrt(-2.0 * std::log(1.0 - uniform(n))) * std::cos(2 * M_PI * uniform(n + 1));
}

static std::array<double, 2> mover_position(const json & m, double time)
{
  const double reach = 1.2, phase = m["phase"], speed = m["speed"];
  const double s = std::fmod(phase + speed * time, 4 * reach);
  const double offset = std::abs(s - 2 * reach) - reach;
  return {m["centre"][0].get<double>() + offset * m["along"][0].get<double>(),
    m["centre"][1].get<double>() + offset * m["along"][1].get<double>()};
}

// Hit points and far ends of empty beams, in the robot frame.
static void scan(
  const Map & world, const json & movers, const Pose & pose, int k, double time,
  Points & hits, Points & misses)
{
  const double range = 3.5, res = 0.05, half = 0.15;
  Points near;
  for (const auto & m : movers) {near.push_back(mover_position(m, time));}
  hits.clear();
  misses.clear();
  for (int i = 0; i < 360; ++i) {
    const double angle = 2 * M_PI * i / 360;
    const double c = std::cos(pose.yaw + angle), s = std::sin(pose.yaw + angle);
    double hit = 0;
    for (int n = 1; n < 350 && hit == 0; ++n) {
      const double x = pose.x + 0.01 * n * c, y = pose.y + 0.01 * n * s;
      const double mx = std::floor(x / res), my = std::floor(y / res);
      bool blocked = mx < 0 || my < 0 || mx >= world.w || my >= world.h;
      if (!blocked) {
        blocked = world.occupied[static_cast<size_t>(my) * world.w + static_cast<size_t>(mx)];
      }
      for (const auto & m : near) {
        blocked = blocked || (std::abs(x - m[0]) <= half && std::abs(y - m[1]) <= half);
      }
      if (blocked) {hit = 0.01 * n;}
    }
    if (hit > 0) {
      const double r = hit + 0.01 * beam_noise(k, i);
      hits.push_back({r * std::cos(angle), r * std::sin(angle)});
    } else {
      misses.push_back({range * std::cos(angle), range * std::sin(angle)});
    }
  }
}

static Points to_world(const Pose & pose, Points points)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  for (auto & p : points) {
    p = {pose.x + c * p[0] - s * p[1], pose.y + s * p[0] + c * p[1]};
  }
  return points;
}

// nav2_collision_monitor's "approach" action with a circular robot.
static void limit(double & v, double & w, const Pose & seen, const Points & world)
{
  const double radius = 0.22, horizon = 1.2, dt = 0.1;
  const double c = std::cos(seen.yaw), s = std::sin(seen.yaw);
  Points points = world;
  for (auto & p : points) {
    const double dx = p[0] - seen.x, dy = p[1] - seen.y;
    p = {c * dx + s * dy, c * dy - s * dx};
  }
  double x = 0, y = 0, yaw = 0;
  for (int k = 0; k <= 12; ++k) {
    int inside = 0;
    for (const auto & p : points) {
      inside += (p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y) <= radius * radius;
    }
    if (inside >= 6) {
      v *= k * dt / horizon;
      w *= k * dt / horizon;
      return;
    }
    if (std::abs(w) < 1e-9) {
      x += v * std::cos(yaw) * dt;
      y += v * std::sin(yaw) * dt;
    } else {
      const double next = yaw + w * dt, r = v / w;
      x += r * (std::sin(next) - std::sin(yaw));
      y -= r * (std::cos(next) - std::cos(yaw));
      yaw = next;
    }
  }
}

// Hand the scan to the real obstacle layer and run a costmap update.
static void observe(Costmap & ros, const Pose & seen, const Points & hits, const Points & misses)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(hits.size() + misses.size());
  sensor_msgs::PointCloud2Iterator<float> it(cloud, "x");
  for (const auto * part : {&hits, &misses}) {
    // Misses lie beyond obstacle_max_range, so they only clear.
    for (const auto & p : *part) {
      it[0] = p[0];
      it[1] = p[1];
      it[2] = 0.2;
      ++it;
    }
  }
  geometry_msgs::msg::Point origin;
  origin.x = seen.x;
  origin.y = seen.y;
  origin.z = 0.2;
  nav2_costmap_2d::Observation observation(origin, cloud, 2.5, 0.0, 3.0, 0.0);
  for (auto & layer : *ros.getLayeredCostmap()->getPlugins()) {
    if (auto obstacles = std::dynamic_pointer_cast<nav2_costmap_2d::ObstacleLayer>(layer)) {
      obstacles->clearStaticObservations(true, true);
      obstacles->addStaticObservation(observation, true, true);
    }
  }
  ros.getLayeredCostmap()->updateMap(seen.x, seen.y, seen.yaw);
}

static void run_navigation(
  const std::string & dir, rclcpp_lifecycle::LifecycleNode::SharedPtr node, const Map & map)
{
  json spec = json::parse(std::ifstream(dir + "/nav2_navigation/scenarios.json"));
  const double dt = spec["dt"], tolerance = spec["goal_tolerance"];
  const double max_ax = spec["max_linear_accel"], max_aw = spec["max_angular_accel"];
  const int costmap_period = spec["costmap_period"], plan_period = spec["plan_period"];

  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = 0.05;
  grid.info.width = map.w;
  grid.info.height = map.h;
  grid.info.origin.orientation.w = 1;
  for (bool o : map.occupied) {grid.data.push_back(o ? 100 : 0);}
  auto publisher = rclcpp::create_publisher<nav_msgs::msg::OccupancyGrid>(
    node, "/map", rclcpp::QoS(1).transient_local().reliable());
  publisher->publish(grid);

  auto global = std::make_shared<Costmap>("mapped_costmap", "/", "mapped_costmap", false);
  auto local = std::make_shared<Costmap>("rolling_costmap", "/", "rolling_costmap", false);
  global->configure();
  local->configure();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(global->get_node_base_interface());
  for (int i = 0; global->getCostmap()->getSizeInCellsX() != map.w; ++i) {
    if (i > 100) {throw std::runtime_error("the static layer never got the map");}
    executor.spin_some(std::chrono::milliseconds(100));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  auto tf = local->getTfBuffer();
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

  pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners(
    "nav2_core", "nav2_core::GlobalPlanner");
  auto planner = planners.createSharedInstance("nav2_navfn_planner::NavfnPlanner");
  planner->configure(node, "GridBased", global->getTfBuffer(), global);
  planner->activate();
  pluginlib::ClassLoader<nav2_core::Controller> controllers("nav2_core", "nav2_core::Controller");
  auto controller = controllers.createSharedInstance("nav2_mppi_controller::MPPIController");
  controller->configure(node, "MPPI", tf, local);
  controller->activate();
  PositionGoalChecker checker(tolerance);

  json results = json::array();
  for (const auto & s : spec["scenarios"]) {
    Map world = map;
    for (const auto & b : s["boxes"]) {
      for (unsigned y = b[1]; y < b[3].get<unsigned>(); ++y) {
        for (unsigned x = b[0]; x < b[2].get<unsigned>(); ++x) {world.occupied[y * map.w + x] = true;}
      }
    }
    global->resetLayers();
    local->resetLayers();
    controller->reset();
    const json & measurement = s["disturbances"]["measurement"];
    const json & gain = s["disturbances"]["gain"];
    std::deque<std::pair<double, double>> pending(
      s["disturbances"]["delay"].get<size_t>(), {0.0, 0.0});
    Pose pose{s["start"][0], s["start"][1], s["start"][2]};
    const Pose goal{s["goal"][0], s["goal"][1], 0};
    double v = 0, w = 0;
    json states = json::array(), control_ms = json::array(), plan_ms = json::array();
    states.push_back({pose.x, pose.y, pose.yaw, v, w});
    std::string status = "timeout", error;
    enum { FOLLOW, WAIT, SPIN, BACK_UP } mode = FOLLOW;
    double left = 0, last_yaw = 0;
    Pose last{0, 0, 0};
    bool has_path = false, replan = true, cleared = false;
    double failing = 0, anchor_time = 0;
    int recoveries = 0;
    Pose anchor = pose;
    Points hits, misses;
    const int steps = static_cast<int>(s["time_limit"].get<double>() / dt);
    for (int k = 0; k < steps; ++k) {
      const double time = k * dt;
      double m[5] = {0, 0, 0, 0, 0};
      if (static_cast<size_t>(k) < measurement.size()) {
        for (int i = 0; i < 5; ++i) {m[i] = measurement[k][i];}
      }
      const Pose seen{pose.x + m[0], pose.y + m[1], pose.yaw + m[2]};
      set_tf(seen);
      if (std::hypot(seen.x - goal.x, seen.y - goal.y) <= tolerance) {
        status = "reached";
        break;
      }
      if (k % costmap_period == 0) {
        scan(world, s["movers"], pose, k, time, hits, misses);
        hits = to_world(seen, hits);
        misses = to_world(seen, misses);
        observe(*local, seen, hits, misses);
      }
      bool failed = false;
      if (k % plan_period == 0) {
        observe(*global, seen, hits, misses);
        replan = true;
      }
      if (replan && mode == FOLLOW) {
        replan = false;
        nav_msgs::msg::Path path;
        const auto t = Clock::now();
        try {
          path = planner->createPlan(
            stamped(seen, node->now()), stamped(goal, node->now()), [] {return false;});
        } catch (const std::exception & e) {
          error = e.what();
        }
        plan_ms.push_back(millis(t));
        if (path.poses.size() >= 2) {
          // The scenarios ask for no final heading: arrive along the path.
          const size_t n = path.poses.size(), back = n - std::min<size_t>(n, 6);
          const auto & a = path.poses[back].pose.position;
          auto & end = path.poses.back().pose;
          const double yaw = std::atan2(end.position.y - a.y, end.position.x - a.x);
          end.orientation.z = std::sin(yaw / 2);
          end.orientation.w = std::cos(yaw / 2);
          controller->setPlan(path);
          has_path = true;
        } else {
          failed = true;
        }
      }

      double cv = 0, cw = 0;
      if (mode == FOLLOW) {
        bool ok = false;
        if (has_path) {
          geometry_msgs::msg::Twist twist;
          twist.linear.x = v + m[3];
          twist.angular.z = w + m[4];
          const auto t = Clock::now();
          try {
            const auto cmd =
              controller->computeVelocityCommands(stamped(seen, node->now()), twist, &checker);
            control_ms.push_back(millis(t));
            cv = cmd.twist.linear.x;
            cw = cmd.twist.angular.z;
            ok = true;
          } catch (const std::exception & e) {
            error = e.what();
          }
        }
        if (ok) {
          failing = 0;
        } else {
          failing += dt;
          failed = failed || failing > 0.3;
        }
        if (std::hypot(seen.x - anchor.x, seen.y - anchor.y) >= 0.5) {
          anchor = seen;
          anchor_time = time;
          cleared = false;
        }
        failed = failed || time - anchor_time > 10.0;
      } else if (mode == WAIT) {
        left -= dt;
        if (left <= 0) {mode = FOLLOW;}
      } else if (mode == SPIN) {
        left -= seen.yaw - last_yaw;
        last_yaw = seen.yaw;
        if (left <= 0) {mode = FOLLOW;} else {cw = 1.0;}
      } else {
        left -= std::hypot(seen.x - last.x, seen.y - last.y);
        last = seen;
        bool blocked = false;
        for (int i = 1; i <= 6; ++i) {
          const double d = 0.05 * i;
          unsigned mx, my;
          if (d > std::max(left, 0.05)) {continue;}
          blocked = blocked || !local->getCostmap()->worldToMap(
            seen.x - d * std::cos(seen.yaw), seen.y - d * std::sin(seen.yaw), mx, my) ||
            local->getCostmap()->getCost(mx, my) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
        }
        if (left <= 0 || blocked) {mode = FOLLOW;} else {cv = -0.15;}
      }

      if (failed) {
        cv = cw = failing = 0;
        anchor = seen;
        anchor_time = time;
        replan = true;
        auto clear = [&] {
            global->resetLayers();
            local->resetLayers();
          };
        if (!cleared) {
          cleared = true;
          clear();
        } else {
          if (recoveries == 6) {
            status = "gave up";
            break;
          }
          switch (recoveries % 4) {
            case 0: clear(); break;
            case 1: mode = SPIN; left = 1.57; last_yaw = seen.yaw; break;
            case 2: mode = WAIT; left = 5.0; break;
            default: mode = BACK_UP; left = 0.3; last = seen;
          }
          ++recoveries;
          has_path = false;
          controller->reset();
        }
        observe(*local, seen, hits, misses);
        observe(*global, seen, hits, misses);
      } else if (mode != FOLLOW) {
        anchor = seen;
        anchor_time = time;
        replan = true;
      }

      limit(cv, cw, seen, hits);
      pending.emplace_back(cv, cw);
      cv = pending.front().first * gain[0].get<double>();
      cw = pending.front().second * gain[1].get<double>();
      pending.pop_front();
      drive(pose, v, w, cv, cw, max_ax, max_aw, dt);
      states.push_back({pose.x, pose.y, pose.yaw, v, w});
    }
    std::cout << "#" << s["id"] << " " << s["kind"] << " " << status << " recoveries " <<
      recoveries << " " << error << std::endl;
    results.push_back(
      {{"id", s["id"]}, {"status", status}, {"states", states}, {"recoveries", recoveries},
        {"compute_ms", control_ms}, {"plan_ms", plan_ms}});
  }
  write(dir + "/nav2_navigation/results_nav2.json", "Nav2 NavFn + MPPI", "stack", results);
}

// ---- Recorded scans through the rolling costmap; compared by
// `parity_benchmark replay`.

static void run_replay(const std::string & dir)
{
  const json scans = json::parse(std::ifstream(dir + "/nav2_replay/scans.json"))["scans"];
  auto local = std::make_shared<Costmap>("rolling_costmap", "/", "rolling_costmap", false);
  local->configure();
  json maps = json::array();
  std::vector<double> times;
  for (size_t k = 0; k < scans.size(); ++k) {
    const auto & s = scans[k];
    const Pose pose{s[1], s[2], s[3]};
    const double angle_min = s[4], step = s[5];
    Points hits;
    for (size_t i = 0; i < s[6].size(); ++i) {
      const double r = s[6][i], angle = pose.yaw + angle_min + i * step;
      if (r >= 0.1 && r < 25.0) {
        hits.push_back({pose.x + r * std::cos(angle), pose.y + r * std::sin(angle)});
      }
    }
    const auto t = Clock::now();
    observe(*local, pose, hits, {});
    times.push_back(millis(t));
    if (k % 10 == 0) {
      auto * map = local->getCostmap();
      const auto * data = map->getCharMap();
      maps.push_back(
        {map->getOriginX(), map->getOriginY(),
          std::vector<int>(data, data + map->getSizeInCellsX() * map->getSizeInCellsY())});
    }
  }
  std::sort(times.begin(), times.end());
  std::cout << "Nav2 costmap update: median " << times[times.size() / 2] << " ms" << std::endl;
  std::ofstream(dir + "/nav2_replay/costmaps_nav2.json") << json{{"maps", maps}};
}

int main(int argc, char ** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() < 3) {
    std::cerr << "usage: nav2_harness DIR (planners|RPP|MPPI|navigation|replay) --ros-args --params-file params.yaml\n";
    return 2;
  }
  const std::string dir = args[1], mode = args[2];
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("nav2_harness");
  node->declare_parameter("controller_frequency", 20.0);
  const Map map = mode == "replay" ? Map{} : read_pgm(dir + "/nav2/map.pgm");
  if (mode == "planners") {
    run_planners(dir, node, map);
  } else if (mode == "replay") {
    run_replay(dir);
  } else if (mode == "navigation") {
    run_navigation(dir, node, map);
  } else {
    run_controller(dir, mode, node, map);
  }
  std::cout.flush();
  std::_Exit(0);  // results are on disk; skip plugin teardown order issues
}
