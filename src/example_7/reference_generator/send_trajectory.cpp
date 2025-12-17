// #include <kdl/chainfksolverpos_recursive.hpp>
// #include <kdl/chainiksolvervel_pinv.hpp>
// #include <kdl/jntarray.hpp>
// #include <kdl/tree.hpp>
// #include <kdl_parser/kdl_parser.hpp>
// #include <rclcpp/rclcpp.hpp>
// #include <trajectory_msgs/msg/joint_trajectory.hpp>
// #include <trajectory_msgs/msg/joint_trajectory_point.hpp>
// #include <cmath>
// #include <cstring>

// int main(int argc, char ** argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<rclcpp::Node>("send_trajectory_scaled");
//   auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
//     "/r6bot_controller/joint_trajectory", 10);

//   // get robot description
//   node->declare_parameter("robot_description", rclcpp::ParameterType::PARAMETER_STRING);
//   std::string robot_description;
//   node->get_parameter("robot_description", robot_description);

//   // create kinematic chain
//   KDL::Tree robot_tree;
//   KDL::Chain chain;
//   if (!kdl_parser::treeFromString(robot_description, robot_tree))
//   {
//     RCLCPP_ERROR(node->get_logger(), "Failed to construct KDL tree");
//     return -1;
//   }
//   robot_tree.getChain("base_link", "tool0", chain);

//   auto joint_positions = KDL::JntArray(chain.getNrOfJoints());
//   auto joint_velocities = KDL::JntArray(chain.getNrOfJoints());
//   KDL::Twist twist;

//   // create KDL solvers
//   auto ik_vel_solver_ = std::make_shared<KDL::ChainIkSolverVel_pinv>(chain, 1e-7);

//   trajectory_msgs::msg::JointTrajectory trajectory_msg;
//   trajectory_msg.header.stamp = node->now();
//   for (unsigned int i = 0; i < chain.getNrOfSegments(); i++)
//   {
//     auto joint = chain.getSegment(i).getJoint();
//     if (joint.getType() != KDL::Joint::Fixed)
//     {
//       trajectory_msg.joint_names.push_back(joint.getName());
//     }
//   }

//   trajectory_msgs::msg::JointTrajectoryPoint trajectory_point_msg;
//   trajectory_point_msg.positions.resize(chain.getNrOfJoints());
//   trajectory_point_msg.velocities.resize(chain.getNrOfJoints());

//   // Scaling factor for robot
//   const double scale = 0.13;

//   double total_time = 3.0;
//   int trajectory_len = 200;
//   double dt = total_time / static_cast<double>(trajectory_len - 1);

//   for (int i = 0; i < trajectory_len; i++)
//   {
//     double t = i / static_cast<double>(trajectory_len - 1);

//     // Scaled endpoint twist
//     twist.vel.x(scale * 2.0 * 0.3 * cos(2 * M_PI * t));
//     twist.vel.y(scale * -0.3 * sin(2 * M_PI * t));
//     twist.vel.z(0.0);
//     twist.rot.x(0.0);
//     twist.rot.y(0.0);
//     twist.rot.z(0.0);

//     // convert cartesian velocity to joint velocities
//     ik_vel_solver_->CartToJnt(joint_positions, twist, joint_velocities);

//     // copy to trajectory point
//     std::memcpy(
//       trajectory_point_msg.positions.data(), joint_positions.data.data(),
//       trajectory_point_msg.positions.size() * sizeof(double));
//     std::memcpy(
//       trajectory_point_msg.velocities.data(), joint_velocities.data.data(),
//       trajectory_point_msg.velocities.size() * sizeof(double));

//     // integrate joint velocities
//     for (unsigned int j = 0; j < joint_positions.rows(); j++)
//       joint_positions(j) += joint_velocities(j) * dt;

//     // set timing
//     double time_point = total_time * t;
//     double time_point_sec = std::floor(time_point);
//     trajectory_point_msg.time_from_start.sec = static_cast<int>(time_point_sec);
//     trajectory_point_msg.time_from_start.nanosec =
//       static_cast<int>((time_point - time_point_sec) * 1e9);

//     trajectory_msg.points.push_back(trajectory_point_msg);
//   }

//   // last point zero velocities
//   auto & last_point_msg = trajectory_msg.points.back();
//   std::fill(last_point_msg.velocities.begin(), last_point_msg.velocities.end(), 0.0);

//   // publish trajectory
//   pub->publish(trajectory_msg);

//   RCLCPP_INFO(node->get_logger(), "Scaled trajectory published.");

//   // keep node alive
//   rclcpp::spin(node);
//   rclcpp::shutdown();
//   return 0;
// }









// #include <kdl/chain.hpp>
// #include <kdl/tree.hpp>
// #include <kdl_parser/kdl_parser.hpp>
// #include <rclcpp/rclcpp.hpp>
// #include <trajectory_msgs/msg/joint_trajectory.hpp>
// #include <trajectory_msgs/msg/joint_trajectory_point.hpp>

// int main(int argc, char ** argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<rclcpp::Node>("send_simple_trajectory");
//   auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
//     "/r6bot_controller/joint_trajectory", 10);

//   // Get robot description
//   node->declare_parameter("robot_description", rclcpp::ParameterType::PARAMETER_STRING);
//   std::string robot_description;
//   node->get_parameter("robot_description", robot_description);

//   // Build chain to get movable joint names
//   KDL::Tree robot_tree;
//   if (!kdl_parser::treeFromString(robot_description, robot_tree)) {
//     RCLCPP_ERROR(node->get_logger(), "Failed to construct KDL tree");
//     return -1;
//   }
//   KDL::Chain chain;
//   robot_tree.getChain("base_link", "tool0", chain);

//   trajectory_msgs::msg::JointTrajectory traj;
//   traj.header.stamp = node->now();

//   for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
//     auto joint = chain.getSegment(i).getJoint();
//     if (joint.getType() != KDL::Joint::Fixed) {
//       traj.joint_names.push_back(joint.getName());
//     }
//   }

//   const int num_joints = traj.joint_names.size();
//   const double total_duration = 20.0;  // Slow cycle for MG90S safety (2 full infinity waves)

//   // 8 waypoints forming a lying figure-8 with Z variation
//   // Format: {pos_joint1, pos_joint2, pos_joint3, time_from_start}
//   // Adjust these joint values to fit your arm's safe workspace (start from home position)
// std::vector<std::pair<std::vector<double>, double>> waypoints = {
//   {{0.0, 0.0, 0.0, 0.0}, 0.0},      // Home
//   {{1.57, 1.0, 0.8, 0.0}, 5.0},     // ~90°, 57°, 46° — big base swing
//   {{0.0, 1.57, 1.2, 0.0}, 10.0},    // Big shoulder/elbow
//   {{-1.57, 1.0, 0.8, 0.0}, 15.0},
//   {{0.0, 0.0, 0.0, 0.0}, 20.0},
//   {{1.57, -1.0, -0.8, 0.0}, 25.0},
//   {{0.0, -1.57, -1.2, 0.0}, 30.0},
//   {{-1.57, -1.0, -0.8, 0.0}, 35.0},
//   {{0.0, 0.0, 0.0, 0.0}, 40.0}
// };
//   for (const auto & wp : waypoints) {
//     trajectory_msgs::msg::JointTrajectoryPoint point;
//     point.positions = wp.first;
//     point.positions.resize(num_joints, 0.0);  // Pad if needed (your arm has 3 joints)
//     point.velocities.resize(num_joints, 0.0);

//     double time_sec = std::floor(wp.second);
//     point.time_from_start.sec = static_cast<int32_t>(time_sec);
//     point.time_from_start.nanosec = static_cast<uint32_t>((wp.second - time_sec) * 1e9);

//     traj.points.push_back(point);
//   }

//   // Zero velocities at end
//   traj.points.back().velocities.assign(num_joints, 0.0);

//   rclcpp::sleep_for(std::chrono::seconds(2));  // Wait for controller to be ready
//   pub->publish(traj);

//   RCLCPP_INFO(node->get_logger(), "Simple 3D infinity-wave trajectory published (8 points).");

//   rclcpp::spin(node);
//   rclcpp::shutdown();
//   return 0;
// }





// #include <kdl/chain.hpp>
// #include <kdl/tree.hpp>
// #include <kdl_parser/kdl_parser.hpp>
// #include <rclcpp/rclcpp.hpp>
// #include <trajectory_msgs/msg/joint_trajectory.hpp>
// #include <trajectory_msgs/msg/joint_trajectory_point.hpp>
// #include <cmath>

// int main(int argc, char ** argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<rclcpp::Node>("send_safe_sine_trajectory");
//   auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
//     "/r6bot_controller/joint_trajectory", 10);

//   // Load robot description
//   node->declare_parameter<std::string>("robot_description", "");
//   std::string robot_description;
//   node->get_parameter("robot_description", robot_description);

//   KDL::Tree robot_tree;
//   if (!kdl_parser::treeFromString(robot_description, robot_tree)) {
//     RCLCPP_ERROR(node->get_logger(), "Failed to construct KDL tree");
//     return -1;
//   }
//   KDL::Chain chain;
//   robot_tree.getChain("base_link", "tool0", chain);

//   trajectory_msgs::msg::JointTrajectory traj;
//   traj.header.stamp = node->now();

//   // Get movable joint names
//   for (const auto& segment : chain.segments) {
//     const KDL::Joint& joint = segment.getJoint();
//     if (joint.getType() != KDL::Joint::Fixed) {
//       traj.joint_names.push_back(joint.getName());
//     }
//   }

//   int num_joints = traj.joint_names.size();

//   // SAFER sinusoidal parameters for miniature MG90S arms
//   const double amplitude_base = 0.4;     // ±40° left-right (safe for base)
//   const double amplitude_shoulder = 0.2; // ±34° up-down
//   const double amplitude_elbow = 0.2;    // ±29° bend
//   const double period = 20.0;            // Slower cycle (12s) for gentleness
//   const int num_points = 4000;            // More points = smoother
//   const double total_time = 32.0;        // Publish 2 full cycles

//   for (int i = 0; i < num_points; ++i) {
//     double t = (total_time * i) / (num_points - 1);
//     double phase = (2.0 * M_PI * t) / period;

//     std::vector<double> positions(3);
//     positions[0] = amplitude_base * sin(phase);                    // Base sine
//     positions[1] = amplitude_shoulder * sin(phase + M_PI/4);       // Shoulder phase shift
//     positions[2] = amplitude_elbow * sin(phase + M_PI/2);          // Elbow phase shift

//     trajectory_msgs::msg::JointTrajectoryPoint point;
//     point.positions = positions;
//     point.positions.resize(num_joints, 0.0);
//     point.velocities.resize(num_joints, 0.0);

//     double secs = std::floor(t);
//     point.time_from_start.sec = static_cast<int32_t>(secs);
//     point.time_from_start.nanosec = static_cast<uint32_t>((t - secs) * 1e9);

//     traj.points.push_back(point);
//   }

//   traj.points.back().velocities.assign(num_joints, 0.0);

//   rclcpp::sleep_for(std::chrono::seconds(2));
//   pub->publish(traj);

//   RCLCPP_INFO(node->get_logger(), "Published SAFE repeatable sinusoidal trajectory!");
//   RCLCPP_INFO(node->get_logger(), "Max angles ~±40° — gentle sine wave on all 3 joints");

//   rclcpp::spin(node);
//   rclcpp::shutdown();
//   return 0;
// }
// #include <kdl/chain.hpp>
// #include <kdl/tree.hpp>
// #include <kdl/chainiksolvervel_pinv.hpp>
// #include <kdl_parser/kdl_parser.hpp>
// #include <rclcpp/rclcpp.hpp>
// #include <trajectory_msgs/msg/joint_trajectory.hpp>
// #include <trajectory_msgs/msg/joint_trajectory_point.hpp>
// #include <cmath>

// int main(int argc, char ** argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<rclcpp::Node>("send_ik_xz_sine");
//   auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
//     "/r6bot_controller/joint_trajectory", 10);

//   // Load URDF
//   node->declare_parameter<std::string>("robot_description", "");
//   std::string robot_description;
//   node->get_parameter("robot_description", robot_description);

//   KDL::Tree robot_tree;
//   if (!kdl_parser::treeFromString(robot_description, robot_tree)) {
//     RCLCPP_ERROR(node->get_logger(), "Failed to construct KDL tree");
//     return -1;
//   }

//   KDL::Chain chain;
//   robot_tree.getChain("base_link", "tool0", chain);

//   auto ik_vel_solver = std::make_shared<KDL::ChainIkSolverVel_pinv>(chain, 1e-5, 200);

//   KDL::JntArray joint_positions(chain.getNrOfJoints());
//   KDL::JntArray joint_velocities(chain.getNrOfJoints());
//   joint_positions.data.setZero();  // Start at home

//   // Trajectory setup
//   trajectory_msgs::msg::JointTrajectory traj;
//   traj.header.stamp = node->now();

//   for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
//     const auto& joint = chain.getSegment(i).getJoint();
//     if (joint.getType() != KDL::Joint::Fixed) {
//       traj.joint_names.push_back(joint.getName());
//     }
//   }

//   int num_joints = traj.joint_names.size();

//   // Parameters for X-Z plane sine motion
//   const double amp_y = 0.06;     // Forward-backward amplitude (meters)
//   const double amp_z = 0.06;     // Up-down amplitude (meters)
//   const double period = 12.0;    // Full cycle every 12 seconds (gentle)
//   const double total_time = 36.0; // 3 full cycles
//   const int num_points = 720;     // Dense for smoothness
//   const double dt = total_time / (num_points - 1);

//   KDL::Twist cart_velocity;

//   for (int i = 0; i < num_points; ++i) {
//     double t = i * dt;
//     double phase = 2.0 * M_PI * t / period;

//     // Desired Cartesian velocity: sine in X and Z, zero in Y
//     cart_velocity.vel = KDL::Vector(
//     0.0,   // X direction (forward-back)
//    amp_y * cos(phase),                  // Y = 0 → stays in X-Z plane
//       amp_z * sin(phase)    // Z direction (up-down)
//     );
//     cart_velocity.rot = KDL::Vector::Zero();  // No rotation

//     // Solve IK velocity
//     int ik_result = ik_vel_solver->CartToJnt(joint_positions, cart_velocity, joint_velocities);
//     if (ik_result < 0) {
//       joint_velocities.data.setZero();  // Safety fallback
//     }

//     // Optional: clamp velocities to prevent any jitter
//     double max_vel = 1.0;  // rad/s (~57°/s)
//     for (unsigned int j = 0; j < joint_velocities.rows(); ++j) {
//       joint_velocities(j) = std::max(-max_vel, std::min(max_vel, joint_velocities(j)));
//     }

//     // Integrate to position
//     joint_positions.data += joint_velocities.data * dt;

//     // Build point
//     trajectory_msgs::msg::JointTrajectoryPoint point;
//     point.positions.assign(joint_positions.data.data(), joint_positions.data.data() + num_joints);
//     point.velocities.assign(joint_velocities.data.data(), joint_velocities.data.data() + num_joints);

//     double secs = std::floor(t);
//     point.time_from_start.sec = static_cast<int32_t>(secs);
//     point.time_from_start.nanosec = static_cast<uint32_t>((t - secs) * 1e9);

//     traj.points.push_back(point);
//   }

//   // Smooth stop
//   traj.points.back().velocities.assign(num_joints, 0.0);

//   rclcpp::sleep_for(std::chrono::seconds(2));
//   pub->publish(traj);

//   RCLCPP_INFO(node->get_logger(), "Published IK-based sinusoidal motion in X-Z plane!");
//   RCLCPP_INFO(node->get_logger(), "End-effector draws smooth vertical ellipse (forward-back + up-down)");

//   rclcpp::spin(node);
//   rclcpp::shutdown();
//   return 0;
// }


#include <kdl/chain.hpp>
#include <kdl/tree.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <cmath>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("send_ik_square_xz");
  auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
    "/r6bot_controller/joint_trajectory", 10);

  // Load URDF
  node->declare_parameter<std::string>("robot_description", "");
  std::string robot_description;
  node->get_parameter("robot_description", robot_description);

  KDL::Tree robot_tree;
  if (!kdl_parser::treeFromString(robot_description, robot_tree)) {
    RCLCPP_ERROR(node->get_logger(), "Failed to construct KDL tree");
    return -1;
  }

  KDL::Chain chain;
  robot_tree.getChain("base_link", "tool0", chain);

  auto ik_vel_solver = std::make_shared<KDL::ChainIkSolverVel_pinv>(chain, 1e-5, 200);

  KDL::JntArray joint_positions(chain.getNrOfJoints());
  KDL::JntArray joint_velocities(chain.getNrOfJoints());
  joint_positions.data.setZero();  // Start at home

  // Trajectory setup
  trajectory_msgs::msg::JointTrajectory traj;
  traj.header.stamp = node->now();

  for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
    const auto& joint = chain.getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::Fixed) {
      traj.joint_names.push_back(joint.getName());
    }
  }

  int num_joints = traj.joint_names.size();

  // Square parameters (safe for miniature arm)
  const double side_length = 0.05;   // Square side ~0.12 m (adjust down if too big)
  const double linear_speed = 0.04;  // m/s — slow and gentle
  const double time_per_side = side_length / linear_speed;
  const int points_per_side = 1000;   // Dense for smoothness
  const double dt = time_per_side / points_per_side;

  KDL::Twist cart_velocity;

  // Four sides of the square in X-Z plane (Y=0)
  std::vector<KDL::Vector> side_velocities = {
    KDL::Vector(linear_speed, 0.0, 0.0),     // Right (+X)
    KDL::Vector(0.0, 0.0, linear_speed),     // Up (+Z)
    KDL::Vector(-linear_speed, 0.0, 0.0),    // Left (-X)
    KDL::Vector(0.0, 0.0, -linear_speed)     // Down (-Z)
  };

  for (const auto& vel_dir : side_velocities) {
    for (int i = 0; i < points_per_side; ++i) {
      double t = i * dt;

      cart_velocity.vel = vel_dir;
      cart_velocity.rot = KDL::Vector::Zero();

      int ik_result = ik_vel_solver->CartToJnt(joint_positions, cart_velocity, joint_velocities);
      if (ik_result < 0) {
        joint_velocities.data.setZero();
      }

      // Clamp velocities for extra safety
      double max_vel = 1.2;  // rad/s
      for (unsigned int j = 0; j < joint_velocities.rows(); ++j) {
        joint_velocities(j) = std::max(-max_vel, std::min(max_vel, joint_velocities(j)));
      }

      joint_positions.data += joint_velocities.data * dt;

      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(joint_positions.data.data(), joint_positions.data.data() + num_joints);
      point.velocities.assign(joint_velocities.data.data(), joint_velocities.data.data() + num_joints);

      double total_t = (&vel_dir - &side_velocities[0]) * time_per_side + t;  // Cumulative time
      double secs = std::floor(total_t);
      point.time_from_start.sec = static_cast<int32_t>(secs);
      point.time_from_start.nanosec = static_cast<uint32_t>((total_t - secs) * 1e9);

      traj.points.push_back(point);
    }
  }

  // Stop smoothly
  traj.points.back().velocities.assign(num_joints, 0.0);

  rclcpp::sleep_for(std::chrono::seconds(2));
  pub->publish(traj);

  RCLCPP_INFO(node->get_logger(), "Published IK-based SQUARE trajectory in X-Z plane!");
  RCLCPP_INFO(node->get_logger(), "End-effector draws a square (side %.2f m) — smooth straight lines", side_length);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
