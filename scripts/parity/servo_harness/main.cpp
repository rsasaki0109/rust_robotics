// Runs the exported servo tasks through MoveIt Servo's C++ interface, in real
// time as its collision checks have a thread and a rate of their own. The arm
// is a perfect one that is where it was sent at once.
//
//   servo_harness TASKS.json SCENE.json RESULTS.json --ros-args --params-file ...
#include <algorithm>
#include <chrono>
#include <fstream>
#include <thread>

#include <moveit_servo/servo.hpp>
#include <moveit_servo/utils/common.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <yaml-cpp/yaml.h>

using Clock = std::chrono::steady_clock;

int main(int argc, char** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() != 4)
  {
    fprintf(stderr, "usage: servo_harness TASKS.json SCENE.json RESULTS.json\n");
    return 1;
  }
  const YAML::Node tasks = YAML::LoadFile(args[1]);
  const YAML::Node world = YAML::LoadFile(args[2]);
  auto node = std::make_shared<rclcpp::Node>("servo_harness");
  auto listener = std::make_shared<servo::ParamListener>(node, "moveit_servo");
  const servo::Params params = listener->get_params();
  const auto names = tasks["joint_names"].as<std::vector<std::string>>();
  const double period = tasks["period"].as<double>();

  auto publisher = node->create_publisher<sensor_msgs::msg::JointState>(params.joint_topic, rclcpp::SystemDefaultsQoS());
  // Joints that are not planned for, such as fingers: they stay at 0.
  std::vector<std::string> others;
  auto publish = [&](const std::vector<double>& q) {
    sensor_msgs::msg::JointState state;
    state.header.stamp = node->now();
    state.name = names;
    state.position = q;
    state.name.insert(state.name.end(), others.begin(), others.end());
    state.position.resize(state.name.size(), 0.0);
    state.velocity.assign(state.name.size(), 0.0);
    publisher->publish(state);
  };
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&] { executor.spin(); });

  auto monitor = moveit_servo::createPlanningSceneMonitor(node, params);
  for (const auto* joint : monitor->getRobotModel()->getActiveJointModels())
    if (std::find(names.begin(), names.end(), joint->getName()) == names.end())
      others.push_back(joint->getName());
  {
    planning_scene_monitor::LockedPlanningSceneRW scene(monitor);
    for (const auto& object : world["objects"])
    {
      moveit_msgs::msg::CollisionObject box;
      box.header.frame_id = world["frame"].as<std::string>();
      box.id = object["name"].as<std::string>();
      box.operation = box.ADD;
      box.primitives.resize(1);
      box.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
      for (const auto& size : object["size"])
        box.primitives[0].dimensions.push_back(size.as<double>());
      geometry_msgs::msg::Pose pose;
      pose.position.x = object["position"][0].as<double>();
      pose.position.y = object["position"][1].as<double>();
      pose.position.z = object["position"][2].as<double>();
      pose.orientation.w = 1.0;
      box.primitive_poses.push_back(pose);
      scene->processCollisionObjectMsg(box);
    }
    for (const auto& pair : world["allowed_collisions"])
      scene->getAllowedCollisionMatrixNonConst().setEntry(pair[0].as<std::string>(), pair[1].as<std::string>(), true);
  }

  std::ofstream out(args[3]);
  out << "{\"kind\": \"servo\", \"planner\": \"" << tasks["label"].as<std::string>("MoveIt Servo") << "\", \"results\": [\n";
  bool first = true;
  for (const auto& task : tasks["tasks"])
  {
    std::vector<double> q = task["start"].as<std::vector<double>>();
    for (int k = 0; k < 20; ++k)
    {
      publish(q);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    moveit_servo::Servo servo(node, listener, monitor);
    const bool to_pose = task["goal"].IsDefined();
    servo.setCommandType(to_pose ? moveit_servo::CommandType::POSE : moveit_servo::CommandType::TWIST);
    auto state = monitor->getStateMonitor()->getCurrentState();
    const auto* group = state->getJointModelGroup(params.move_group_name);
    state->setJointGroupPositions(group, q);
    state->setJointGroupVelocities(group, std::vector<double>(q.size(), 0.0));
    state->update();
    moveit_servo::KinematicState begin(static_cast<int>(q.size()));
    begin.joint_names = group->getActiveJointModelNames();
    begin.positions = Eigen::Map<Eigen::VectorXd>(q.data(), q.size());
    servo.resetSmoothing(begin);
    moveit_servo::KinematicState last = begin;
    // For the first collision checks.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    moveit_servo::TwistCommand command{ world["frame"].as<std::string>(), Eigen::Vector<double, 6>::Zero() };
    moveit_servo::PoseCommand pose{ world["frame"].as<std::string>(), Eigen::Isometry3d::Identity() };
    if (to_pose)
    {
      const auto goal = task["goal"].as<std::vector<double>>();
      pose.pose = Eigen::Translation3d(goal[0], goal[1], goal[2]) *
                  Eigen::Quaterniond(goal[3], goal[4], goal[5], goal[6]);
    }
    else
      for (int i = 0; i < 6; ++i)
        command.velocities[i] = task["twist"][i].as<double>();
    const int steps = task["steps"].as<int>(), stop = task["stop"].as<int>();
    std::vector<std::vector<double>> path{ q };
    std::vector<double> times;
    std::vector<int> statuses;
    auto next = Clock::now();
    for (int k = 0; k < steps + stop; ++k)
    {
      // As the loop of MoveIt's servo_node: once commands stop coming it halts
      // smoothly, and when it is invalid or halted for a collision nothing is
      // sent, so that the arm stays where it is.
      const auto start = Clock::now();
      bool moves = true;
      moveit_servo::KinematicState wanted;
      if (k < steps)
      {
        wanted = to_pose ? servo.getNextJointState(state, pose) : servo.getNextJointState(state, command);
      }
      else
      {
        const auto halt = servo.smoothHalt(last);
        moves = !halt.first;
        wanted = halt.second;
      }
      times.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start).count());
      const auto status = servo.getStatus();
      statuses.push_back(static_cast<int>(status));
      if (moves && status != moveit_servo::StatusCode::INVALID && status != moveit_servo::StatusCode::HALT_FOR_COLLISION)
      {
        last = wanted;
        q.assign(wanted.positions.data(), wanted.positions.data() + wanted.positions.size());
      }
      else
      {
        last.velocities.setZero();
        last.accelerations.setZero();
        servo.resetSmoothing(last);
      }
      state->setJointGroupPositions(group, last.positions);
      state->setJointGroupVelocities(group, last.velocities);
      state->update();
      publish(q);
      path.push_back(q);
      next += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(period));
      std::this_thread::sleep_until(next);
    }
    servo.setCollisionChecking(false);
    out << (first ? "" : ",\n") << "{\"id\": " << task["id"].as<int>() << ", \"positions\": [";
    first = false;
    for (size_t k = 0; k < path.size(); ++k)
    {
      out << (k ? ",[" : "[");
      for (size_t j = 0; j < path[k].size(); ++j)
      {
        char text[32];
        snprintf(text, sizeof text, "%s%.10g", j ? "," : "", path[k][j]);
        out << text;
      }
      out << "]";
    }
    out << "], \"times_us\": [";
    for (size_t k = 0; k < times.size(); ++k)
      out << (k ? "," : "") << times[k];
    out << "], \"status\": [";
    for (size_t k = 0; k < statuses.size(); ++k)
      out << (k ? "," : "") << statuses[k];
    out << "]}";
    printf("#%d\n", task["id"].as<int>());
    fflush(stdout);
  }
  out << "\n]}\n";
  out.close();
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
