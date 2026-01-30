// includes
// ros2 rclcpp includes
#include "rclcpp/executors.hpp"                         // executors
#include "rclcpp/executors/multi_threaded_executor.hpp" // multithreaded executor
#include "rclcpp/node.hpp"                              // base node
// header includes
#include "cpp_basics_project/robot_interface_class.hpp" // robot interface class
// standard cpp includes
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string.h>
#include <string>
#include <thread>
#include <vector>

//~//~// start your class after this line //~//~//
// TODO: Practice presenting in English on the real robot.

class RobotControl {
  std::string userInput;
  bool shouldQuit;

  void inputThread() {
    shouldQuit = false;
    while (true) {
      std::getline(std::cin, userInput);
      if (userInput == "q") {
        shouldQuit = true;
      }
    }
  }

  double const LINEAR_SPEED_NO_OBSTACLE = 0.1;
  double const LINEAR_SPEED_APPROACHING_OBSTACLE = 0.05;
  double const ANGULAR_SPEED = 25;
  double const THRESHOLD_STOP = 0.3;
  double const THRESHOLD_SLOW_DOWN = 0.4;
  int const MIN_SAME_RANGE_COUNT_TO_DECLARE_WALL = 10;

public:
  RobotControl(std::shared_ptr<RobotInterface> robot_interface_external) {
    robot_interface = robot_interface_external;
  }

  ~RobotControl() { robot_interface = nullptr; }

  //~//~// add public functions & variables after this line //~//~//
  double *get_linear_and_angular_velocities() {
    double *velocities = new double[2];
    velocities[0] = robot_interface->linear_velocity;
    velocities[1] = robot_interface->angular_velocity;
    return velocities;
  }

  void stop_robot() {
    std::cout << "Stopping..." << std::endl;
    robot_interface->linear_velocity = 0;
    robot_interface->angular_velocity = 0;
  }

  void move_robot_front(double linear_speed) {
    std::cout << "Moving forward at a speed of " << linear_speed << " cm/s..."
              << std::endl;
    robot_interface->linear_velocity = linear_speed;
    print_velocities();
  }

  void move_robot_back(double linear_speed) {
    std::cout << "Moving backwards at a speed of " << linear_speed << " cm/s..."
              << std::endl;
    robot_interface->linear_velocity = -linear_speed;
    print_velocities();
  }

  void turn_robot_left(double angular_speed) {
    std::cout << "Turning left at a speed of " << angular_speed << " rad/s..."
              << std::endl;
    robot_interface->angular_velocity = angular_speed;
    print_velocities();
  }

  void turn_robot_right(double angular_speed) {
    std::cout << "Turning right at a speed of " << angular_speed << " rad/s..."
              << std::endl;
    robot_interface->angular_velocity = -angular_speed;
    print_velocities();
  }

  void timed_move_front(double linear_speed, int seconds) {
    stop_robot();
    std::cout << "Moving forward at a speed of " << linear_speed << " cm/s for "
              << seconds << " seconds..." << std::endl;
    robot_interface->linear_velocity = linear_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    stop_robot();
  }

  void timed_move_back(double linear_speed, int seconds) {
    stop_robot();
    std::cout << "Moving backwards at a speed of " << linear_speed
              << " cm/s for " << seconds << " seconds..." << std::endl;
    robot_interface->linear_velocity = -linear_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    stop_robot();
  }

  void timed_turn_left(double angular_speed, int seconds) {
    stop_robot();
    std::cout << "Turning left at a speed of " << angular_speed << " rad/s for "
              << seconds << " seconds..." << std::endl;
    robot_interface->angular_velocity = angular_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    stop_robot();
  }

  void timed_turn_right(double angular_speed, int seconds) {
    stop_robot();
    std::cout << "Turning right at a speed of " << angular_speed
              << " rad/s for " << seconds << " seconds..." << std::endl;
    robot_interface->angular_velocity = -angular_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    stop_robot();
  }

  void move_distance_front(double linear_speed, double distance_in_cm) {
    stop_robot();
    std::cout << "Moving forward at a speed of " << linear_speed
              << " cm/s for a distance of " << distance_in_cm
              << " centimeters..." << std::endl;
    double movement_time = distance_in_cm / linear_speed;
    robot_interface->linear_velocity = linear_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::duration<double>(movement_time));
    stop_robot();
  }

  void move_distance_back(double linear_speed, double distance_in_cm) {
    stop_robot();
    std::cout << "Moving backwards at a speed of " << linear_speed
              << " cm/s for a distance of " << distance_in_cm
              << " centimeters..." << std::endl;
    double movement_time = distance_in_cm / linear_speed;
    robot_interface->linear_velocity = -linear_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::duration<double>(movement_time));
    stop_robot();
  }

  void turn_angle_left(double angular_speed, double angle_in_radians) {
    stop_robot();
    std::cout << "Turning left at a speed of " << angular_speed
              << " rad/s for an angle of " << angle_in_radians << " radians..."
              << std::endl;
    double movement_time = angle_in_radians / angular_speed;
    robot_interface->angular_velocity = angular_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::duration<double>(movement_time));
    stop_robot();
  }

  void turn_angle_right(double angular_speed, double angle_in_radians) {
    stop_robot();
    std::cout << "Turning right at a speed of " << angular_speed
              << " rad/s for an angle of " << angle_in_radians << " radians..."
              << std::endl;
    double movement_time = angle_in_radians / angular_speed;
    robot_interface->angular_velocity = -angular_speed;
    print_velocities();
    std::this_thread::sleep_for(std::chrono::duration<double>(movement_time));
    stop_robot();
  }

  double get_minimum_scan_angle() { return robot_interface->scan_angle_min; }

  double get_maximum_scan_angle() { return robot_interface->scan_angle_max; }

  double get_angle_increment() { return robot_interface->scan_angle_increment; }

  double get_minimum_scan_range() { return robot_interface->scan_range_min; }

  double get_maximum_scan_range() { return robot_interface->scan_range_max; }

  std::vector<double> get_all_scan_ranges() {
    return robot_interface->scan_ranges;
  }

  double get_scan_range_by_index(unsigned int index) {
    if (index >= robot_interface->scan_ranges.size()) {
      std::cout << "Index out of bounds - max value permitted is: "
                << (robot_interface->scan_ranges.size() - 1)
                << ", Index looked after is: " << index << std::endl;
    }
    return robot_interface->scan_ranges.at(index);
  }

  double get_front_scan_range() { return get_scan_range_by_index(360); }

  double get_back_scan_range() { return get_scan_range_by_index(0); }

  double get_left_scan_range() { return get_scan_range_by_index(540); }

  double get_right_scan_range() { return get_scan_range_by_index(180); }

  double *get_minimum_non_inf_range_and_index() {
    double *ret = new double[2];
    ret[0] = std::numeric_limits<double>::max();
    ret[1] = -1;
    for (int i = 0; i < 720; i++) {
      double scan_range = get_scan_range_by_index(i);
      if (std::isinf(scan_range) == false && scan_range < ret[0]) {
        ret[0] = scan_range;
        ret[1] = i;
      }
    }
    return ret;
  }

  double *get_maximum_non_inf_range_and_index() {
    double *ret = new double[2];
    ret[0] = std::numeric_limits<double>::min();
    ret[1] = -1;
    for (int i = 0; i < 720; i++) {
      double scan_range = get_scan_range_by_index(i);
      if (std::isinf(scan_range) == false && scan_range > ret[0]) {
        ret[0] = scan_range;
        ret[1] = i;
      }
    }
    return ret;
  }

  std::map<int, double> get_current_position() {
    std::map<int, double> odometry;
    odometry[1] = robot_interface->odom_position_x;
    odometry[2] = robot_interface->odom_position_y;
    odometry[3] = robot_interface->odom_position_z;
    return odometry;
  }

  std::map<int, double> get_current_orientation() {
    std::map<int, double> odometry;
    odometry[1] = robot_interface->odom_orientation_r;
    odometry[2] = robot_interface->odom_orientation_p;
    odometry[3] = robot_interface->odom_orientation_y;
    return odometry;
  }

  double get_euclidean_distance(std::map<int, double> position_1,
                                std::map<int, double> position_2) {
    return std::pow((std::pow(position_2[1] - position_1[1], 2) +
                     std::pow(position_2[2] - position_1[2], 2)),
                    0.5);
  }

  std::map<int, double> get_angular_velocities() {
    std::map<int, double> angular_velocities;
    angular_velocities[1] = robot_interface->imu_angular_velocity_x;
    angular_velocities[2] = robot_interface->imu_angular_velocity_y;
    angular_velocities[3] = robot_interface->imu_angular_velocity_z;
    return angular_velocities;
  }

  std::map<int, double> get_linear_acceleration() {
    std::map<int, double> linear_acceleration;
    linear_acceleration[1] = robot_interface->imu_linear_acceleration_x;
    linear_acceleration[2] = robot_interface->imu_linear_acceleration_y;
    linear_acceleration[3] = robot_interface->imu_linear_acceleration_z;
    return linear_acceleration;
  }

  void test() {
    std::cout << "Press enter to see the robot move forward. Press enter again "
                 "to stop the robot."
              << std::endl;
    std::cin.get();
    move_robot_front(LINEAR_SPEED_NO_OBSTACLE);
    std::cin.get();
    stop_robot();
    std::cout << "Press enter to see the robot move backwards. Press enter "
                 "again to stop the robot."
              << std::endl;
    std::cin.get();
    move_robot_back(LINEAR_SPEED_NO_OBSTACLE);
    std::cin.get();
    stop_robot();
    //  ------------------------ //
    std::map<int, double> cur_position = get_current_position();
    std::cout << "Position: " << cur_position[1] << ", " << cur_position[2]
              << ", " << cur_position[3] << std::endl;
    std::map<int, double> cur_orientation = get_current_orientation();
    std::cout << "Orientation: " << cur_orientation[1] << ", "
              << cur_orientation[2] << ", " << cur_orientation[3] << std::endl;
    std::cin.get();
    // ------------------------ //
    std::cout << "Press enter to see the robot turn left. Press enter again to "
                 "stop the robot."
              << std::endl;
    std::cin.get();
    turn_robot_left(ANGULAR_SPEED);
    std::cin.get();
    stop_robot();
    std::cout << "Press enter to see the robot turn right. Press enter again "
                 "to stop the robot."
              << std::endl;
    std::cin.get();
    turn_robot_right(ANGULAR_SPEED);
    std::cin.get();
    stop_robot();
    // ------------------------ //
    std::cout << "Press enter to see the robot move forward for 1 second."
              << std::endl;
    std::cin.get();
    timed_move_front(LINEAR_SPEED_NO_OBSTACLE, 1);
    std::cout << "Press enter to see the robot move backwards for 1 second."
              << std::endl;
    std::cin.get();
    timed_move_back(LINEAR_SPEED_NO_OBSTACLE, 1);
    std::cout << "Press enter to see the robot turn left for 1 second."
              << std::endl;
    std::cin.get();
    timed_turn_left(ANGULAR_SPEED, 1);
    std::cout << "Press enter to see the robot turn right for 1 second."
              << std::endl;
    std::cin.get();
    timed_turn_right(ANGULAR_SPEED, 1);
    // ------------------------ //
    std::cout << "Press enter to see the robot move forward for a distance of "
                 "4 centimeters."
              << std::endl;
    std::cin.get();
    move_distance_front(LINEAR_SPEED_NO_OBSTACLE, 0.04);
    std::cout
        << "Press enter to see the robot move backwards for a distance of "
           "4 centimeters."
        << std::endl;
    std::cin.get();
    move_distance_back(LINEAR_SPEED_NO_OBSTACLE, 0.04);
    std::cout << "Press enter to see the robot turn left for 1.5708 radians, "
                 "which are equal to 90 degrees."
              << std::endl;
    std::cin.get();
    turn_angle_left(ANGULAR_SPEED, 1.5708);
    std::cout << "Press enter to see the robot turn right for 1.5708 radians, "
                 "which are equal to 90 degrees."
              << std::endl;
    std::cin.get();
    turn_angle_right(ANGULAR_SPEED, 1.5708);
    // ------------------------ //
    std::cout << "Press enter to see vital information about the scan angles "
                 "of the robot."
              << std::endl;
    std::cin.get();
    std::cout << "minimum scan angle: " << get_minimum_scan_angle()
              << std::endl;
    std::cout << "maximum scan angle: " << get_maximum_scan_angle()
              << std::endl;
    std::cout << "angle increment: " << get_angle_increment() << std::endl;
    std::cout << "minimum scan range: " << get_minimum_scan_range()
              << std::endl;
    std::cout << "maximum scan range: " << get_maximum_scan_range()
              << std::endl;
    // ------------------------ //
    std::cout << "Press enter to show the scan values for all angles by index."
              << std::endl;
    std::cin.get();
    std::vector<double> scan_ranges = get_all_scan_ranges();
    for (long unsigned i = 0; i < scan_ranges.size(); i++) {
      std::cout << i << ": " << scan_ranges[i] << std::endl;
    }
    std::cout
        << "Press enter to show scan range values for important directions."
        << get_scan_range_by_index(0) << std::endl;
    std::cin.get();
    std::cout << "Scan range by index 0: " << get_scan_range_by_index(0)
              << std::endl;
    std::cout << "Front scan range: " << get_front_scan_range() << std::endl;
    std::cout << "Back scan range: " << get_back_scan_range() << std::endl;
    std::cout << "Left scan range: " << get_left_scan_range() << std::endl;
    std::cout << "Right scan range: " << get_right_scan_range() << std::endl;
    // ------------------------ //
    std::cout << "Press enter calculate the overall distance the robot "
                 "travelled since the start of this test."
              << std::endl;
    std::cin.get();
    std::map<int, double> new_position = get_current_position();
    double distance = get_euclidean_distance(cur_position, new_position);
    std::cout << "Distance travelled: " << distance << std::endl;
    // ------------------------ //
    std::cout << "Press enter to print the linear accelerations and angular "
                 "velocities"
              << std::endl;
    std::cin.get();
    std::map<int, double> linear_acceleration = get_linear_acceleration();
    std::cout << "Linear acceleration: " << linear_acceleration[1] << ", "
              << linear_acceleration[2] << ", " << linear_acceleration[3]
              << std::endl;
    std::map<int, double> angular_velocities = get_angular_velocities();
    std::cout << "Angular velocities: " << angular_velocities[1] << ", "
              << angular_velocities[2] << ", " << angular_velocities[3]
              << std::endl;
  }

  void check_obstacle() {
    double *front_laser_scans = _get_front_laser_scans();
    double min_front_scan = _get_min_scan(front_laser_scans);
    _check_obstacle(min_front_scan, front_laser_scans);
  }

  void print_current_direction() {
    std::map<int, double> orientations = get_current_orientation();
    double yaw = orientations[3];
    std::string direction;
    if (yaw > -0.196349375 && yaw <= 0.196349375) {
      direction = "-N-";
    } else if (yaw > 0.589048125 && yaw >= 0.196349375) {
      direction = "NNW";
    } else if (yaw < 0.981746875 && yaw >= 0.589048125) {
      direction = "N-W";
    } else if (yaw < 1.374445625 && yaw >= 0.981746875) {
      direction = "WNW";
    } else if (yaw < 1.767144375 && yaw >= 1.374445625) {
      direction = "-W-";
    } else if (yaw < 2.159843125 && yaw >= 1.767144375) {
      direction = "WSW";
    } else if (yaw < 2.552541875 && yaw >= 2.159843125) {
      direction = "S-W";
    } else if (yaw < 2.945240625 && yaw >= 2.552541875) {
      direction = "SSW";
    } else if (yaw < -2.945240625 || yaw >= 2.945240625) {
      direction = "-S-";
    } else if (yaw < -2.552541875 && yaw >= -2.945240625) {
      direction = "SSE";
    } else if (yaw < -2.159843125 && yaw >= -2.552541875) {
      direction = "S-E";
    } else if (yaw < -1.767144375 && yaw >= -2.159843125) {
      direction = "ESE";
    } else if (yaw < -1.374445625 && yaw >= -1.767144375) {
      direction = "-E-";
    } else if (yaw < -0.981746875 && yaw >= -1.374445625) {
      direction = "ENE";
    } else if (yaw < -0.589048125 && yaw >= -0.981746875) {
      direction = "N-E";
    } else {
      direction = "NNE";
    }
    std::cout << direction << std::endl;
  }

  void run_naive_obstacle_avoider() {
    std::thread user_input_listener(&RobotControl::inputThread, this);
    std::cout << "Enter 'q' any time to stop. Press Enter to begin."
              << std::endl;
    std::cin.get();
    std::map<int, double> prev_position = get_current_position();
    double distance = 0.0;
    int no_linear_movement_count = 0;
    while (true) {
      double min_front = _get_min_front_scan();
      double min_front_right = _get_min_front_right_scan();
      double min_front_left = _get_min_front_left_scan();
      double min_left = _get_min_left_scan();
      double min_right = _get_min_right_scan();

      if (_no_obstacle_in_front(min_front)) {
        no_linear_movement_count = 0;
        double speed = min_front > THRESHOLD_SLOW_DOWN
                           ? LINEAR_SPEED_NO_OBSTACLE
                           : LINEAR_SPEED_APPROACHING_OBSTACLE;
        move_robot_front(speed);
        if (_front_left_blocked_but_front_right_free(min_front_left,
                                                     min_front_right)) {
          turn_robot_right(ANGULAR_SPEED / 2);
        } else if (_front_right_blocked_but_front_left_free(min_front_right,
                                                            min_front_left)) {
          turn_robot_left(ANGULAR_SPEED / 2);
        }
      } else { // Obstacle in front
        no_linear_movement_count++;
        double angular_movement_speed =
            ANGULAR_SPEED +
            (0.1 * no_linear_movement_count); // Preventing the robot from
                                              // getting stuck
        if (min_left < min_right) {
          turn_robot_right(angular_movement_speed);
        } else {
          turn_robot_left(angular_movement_speed);
        }
      }

      std::map<int, double> cur_position = get_current_position();
      double distance_in_current_iteration =
          get_euclidean_distance(prev_position, cur_position);
      distance = distance + distance_in_current_iteration;
      std::cout << "Distance travelled: " << distance << std::endl;
      prev_position = cur_position;

      std::map<int, double> angular_velocities = get_angular_velocities();
      std::string angular_velocity =
          std::to_string(angular_velocities[1]) + ", " +
          std::to_string(angular_velocities[2]) + ", " +
          std::to_string(angular_velocities[3]);
      std::cout << "Angular velocity: " << angular_velocity << std::endl;

      std::map<int, double> linear_acceleration_values =
          get_linear_acceleration();
      std::string linear_acceleration =
          std::to_string(linear_acceleration_values[0]) + ", " +
          std::to_string(linear_acceleration_values[1]) + ", " +
          std::to_string(linear_acceleration_values[2]);
      std::cout << "Linear acceleration: " << linear_acceleration << std::endl;

      std::cout << "Obstacle prediction:" << std::endl;
      check_obstacle();
      std::cout << "Current direction:" << std::endl;
      print_current_direction();

      std::this_thread::sleep_for(std::chrono::seconds(1));
      stop_robot();

      if (shouldQuit) {
        // Wait for stop operation to finish.
        std::this_thread::sleep_for(std::chrono::seconds(1));
        break;
      }
    }

    user_input_listener.detach();
  }

private:
  //~//~// add private functions & variables after this line //~//~//
  std::shared_ptr<RobotInterface> robot_interface;

  bool _no_obstacle_in_front(double min_front) {
    return min_front > THRESHOLD_STOP;
  }

  bool _front_left_blocked_but_front_right_free(double min_front_left,
                                                double min_front_right) {
    return min_front_left <= THRESHOLD_STOP && min_front_right > THRESHOLD_STOP;
  }

  bool _front_right_blocked_but_front_left_free(double min_front_right,
                                                double min_front_left) {
    return min_front_right <= THRESHOLD_STOP && min_front_left > THRESHOLD_STOP;
  }

  void print_velocities() {
    double *velocities = get_linear_and_angular_velocities();
    std::cout << "linear velocity: " << velocities[0]
              << ", angular velocity: " << velocities[1] << std::endl;
  }

  double _get_min_front_scan() {
    double *front_laser_scans = _get_front_laser_scans();
    return _get_min_scan(front_laser_scans);
  }

  double _get_min_front_right_scan() {
    double *front_right_laser_scans = _get_front_right_laser_scans();
    return _get_min_scan(front_right_laser_scans);
  }

  double _get_min_front_left_scan() {
    double *front_left_laser_scans = _get_front_left_laser_scans();
    return _get_min_scan(front_left_laser_scans);
  }

  double _get_min_left_scan() {
    double *left_laser_scans = _get_left_laser_scans();
    return _get_min_scan(left_laser_scans);
  }

  double _get_min_right_scan() {
    double *right_laser_scans = _get_right_laser_scans();
    return _get_min_scan(right_laser_scans);
  }

  double *_get_front_laser_scans() { return _get_90_deg_laser_scans(315); }

  double *_get_front_right_laser_scans() {
    return _get_90_deg_laser_scans(225);
  }

  double *_get_front_left_laser_scans() { return _get_90_deg_laser_scans(405); }

  double *_get_left_laser_scans() { return _get_90_deg_laser_scans(495); }

  double *_get_right_laser_scans() { return _get_90_deg_laser_scans(135); }

  double *_get_90_deg_laser_scans(int start_angle) {
    double *laser_scans = new double[90];
    for (int i = 0; i < 90; i++) {
      laser_scans[i] = get_scan_range_by_index(i + start_angle);
    }
    return laser_scans;
  }

  double _get_min_scan(double *laser_scans) {
    double min_scan = std::numeric_limits<double>::max();
    for (int j = 0; j < 90; j++) {
      if (std::isinf(laser_scans[j]) == false && laser_scans[j] < min_scan) {
        min_scan = laser_scans[j];
      }
    }
    return min_scan;
  }

  void _check_obstacle(double min_scan, double *laser_scans) {
    if (min_scan > THRESHOLD_STOP) {
      std::cout << "none" << std::endl;
      return;
    }

    std::vector<double> ranges_in_cm = std::vector<double>();
    for (int j = 0; j < 90; j++) {
      if (std::isinf(laser_scans[j]) == false) {
        double range_in_cm = laser_scans[j] * 100;
        ranges_in_cm.push_back(range_in_cm);
      }
    }
    std::map<double, int> same_range_count = std::map<double, int>();
    for (double range_in_cm : ranges_in_cm) {
      if (same_range_count[range_in_cm] >=
          MIN_SAME_RANGE_COUNT_TO_DECLARE_WALL) {
        std::cout << "wall" << std::endl;
        return;
      } else {
        same_range_count[range_in_cm]++;
      }
    }
    std::cout << "obstacle" << std::endl;
  }
}; // class RobotControl

//~//~// finish your class before this line //~//~//

void sleep_ms(int milliseconds) {
  // function to sleep the main thread for specified milliseconds
  std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

void spin_node(rclcpp::executors::MultiThreadedExecutor *executor) {
  // make the robot interface program to run in a separate thread
  // NOTE: THE ROBOT WILL NOT WORK IF THIS FUNCTION IS REMOVED !!!
  executor->spin();
}

int main(int argc, char **argv) {

  // initialize ros2 with cpp
  rclcpp::init(argc, argv);
  // instantiate robot interface program module as a global variable
  std::shared_ptr<RobotInterface> robot_interface =
      std::make_shared<RobotInterface>();
  // start robot interface program execution
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(robot_interface);
  // run robot interface program in a separate thread
  std::thread executor_thread(spin_node, &executor);
  // wait for a few seconds for program to initialize
  std::cout << "Getting Ready in 5 Seconds... \n";
  sleep_ms(5000);
  std::cout << "READY !!! \n";

  // set global default decimal precision to 3
  std::cout << std::fixed << std::setprecision(3);

  try {
    //~//~// start your program after this line //~//~//

    ////////// |~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~| //////////
    ////////// | ! YOU ARE ON YOUR OWN FROM HERE ! | //////////
    ////////// |~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~| //////////

    //~//~// write code here to run only once //~//~//
    // RobotControl robot_control = RobotControl(robot_interface);
    // robot_control.test();

    RobotControl robot_control = RobotControl(robot_interface);
    robot_control.run_naive_obstacle_avoider();

    //~//~// write code here to run continuously //~//~//
    // while (true) {
    //  sleep_ms(100); // replace sleep with your program code
    //}

    //~//~// finish your program before this line //~//~//
  } catch (...) {
    // stop the robot
    robot_interface->linear_velocity = 0.000;
    robot_interface->angular_velocity = 0.000;
    sleep_ms(500);
    // clean up before shutdown
    executor.cancel();
    executor.remove_node(robot_interface);
  }

  // shutdown ros2
  rclcpp::shutdown();

  return 0;
}

// End of Code
