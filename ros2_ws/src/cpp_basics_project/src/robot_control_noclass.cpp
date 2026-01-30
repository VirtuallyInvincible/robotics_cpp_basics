// includes
// ros2 rclcpp includes
#include "rclcpp/executors.hpp"                         // executors
#include "rclcpp/executors/multi_threaded_executor.hpp" // multithreaded executor
#include "rclcpp/node.hpp"                              // base node
// header includes
#include "cpp_basics_project/robot_interface_class.hpp" // robot interface class
// standard cpp includes
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// instantiate robot interface program as a global variable
std::shared_ptr<RobotInterface> robot_interface;

double const LINEAR_MOVEMENT_SPEED = 0.1;
double const ANGULAR_MOVEMENT_SPEED = 1.7;

//~//~// start your function definitions after this line //~//~//
double *get_linear_and_angular_velocities() {
  double *velocities = new double[2];
  velocities[0] = robot_interface->linear_velocity;
  velocities[1] = robot_interface->angular_velocity;
  return velocities;
}

void print_velocities() {
  double *velocities = get_linear_and_angular_velocities();
  std::cout << "linear velocity: " << velocities[0]
            << ", angular velocity: " << velocities[1] << std::endl;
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
  std::cout << "Moving backwards at a speed of " << linear_speed << " cm/s for "
            << seconds << " seconds..." << std::endl;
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
  std::cout << "Turning right at a speed of " << angular_speed << " rad/s for "
            << seconds << " seconds..." << std::endl;
  robot_interface->angular_velocity = -angular_speed;
  print_velocities();
  std::this_thread::sleep_for(std::chrono::seconds(seconds));
  stop_robot();
}

void move_distance_front(double linear_speed, double distance_in_cm) {
  stop_robot();
  std::cout << "Moving forward at a speed of " << linear_speed
            << " cm/s for a distance of " << distance_in_cm << " centimeters..."
            << std::endl;
  double movement_time = distance_in_cm / linear_speed;
  robot_interface->linear_velocity = linear_speed;
  print_velocities();
  std::this_thread::sleep_for(std::chrono::duration<double>(movement_time));
  stop_robot();
}

void move_distance_back(double linear_speed, double distance_in_cm) {
  stop_robot();
  std::cout << "Moving backwards at a speed of " << linear_speed
            << " cm/s for a distance of " << distance_in_cm << " centimeters..."
            << std::endl;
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
  assert(index < robot_interface->scan_ranges.size() &&
         "Index out of bounds - max value permitted is: " +
             (robot_interface->scan_ranges.size() - 1));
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
  move_robot_front(LINEAR_MOVEMENT_SPEED);
  std::cin.get();
  stop_robot();
  std::cout << "Press enter to see the robot move backwards. Press enter "
               "again to stop the robot."
            << std::endl;
  std::cin.get();
  move_robot_back(LINEAR_MOVEMENT_SPEED);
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
  turn_robot_left(ANGULAR_MOVEMENT_SPEED);
  std::cin.get();
  stop_robot();
  std::cout << "Press enter to see the robot turn right. Press enter again "
               "to stop the robot."
            << std::endl;
  std::cin.get();
  turn_robot_right(ANGULAR_MOVEMENT_SPEED);
  std::cin.get();
  stop_robot();
  // ------------------------ //
  std::cout << "Press enter to see the robot move forward for 1 second."
            << std::endl;
  std::cin.get();
  timed_move_front(LINEAR_MOVEMENT_SPEED, 1);
  std::cout << "Press enter to see the robot move backwards for 1 second."
            << std::endl;
  std::cin.get();
  timed_move_back(LINEAR_MOVEMENT_SPEED, 1);
  std::cout << "Press enter to see the robot turn left for 1 second."
            << std::endl;
  std::cin.get();
  timed_turn_left(ANGULAR_MOVEMENT_SPEED, 1);
  std::cout << "Press enter to see the robot turn right for 1 second."
            << std::endl;
  std::cin.get();
  timed_turn_right(ANGULAR_MOVEMENT_SPEED, 1);
  // ------------------------ //
  std::cout << "Press enter to see the robot move forward for a distance of "
               "4 centimeters."
            << std::endl;
  std::cin.get();
  move_distance_front(LINEAR_MOVEMENT_SPEED, 0.04);
  std::cout << "Press enter to see the robot move backwards for a distance of "
               "4 centimeters."
            << std::endl;
  std::cin.get();
  move_distance_back(LINEAR_MOVEMENT_SPEED, 0.04);
  std::cout << "Press enter to see the robot turn left for 1.5708 radians, "
               "which are equal to 90 degrees."
            << std::endl;
  std::cin.get();
  turn_angle_left(ANGULAR_MOVEMENT_SPEED, 1.5708);
  std::cout << "Press enter to see the robot turn right for 1.5708 radians, "
               "which are equal to 90 degrees."
            << std::endl;
  std::cin.get();
  turn_angle_right(ANGULAR_MOVEMENT_SPEED, 1.5708);
  // ------------------------ //
  std::cout << "Press enter to see vital information about the scan angles "
               "of the robot."
            << std::endl;
  std::cin.get();
  std::cout << "minimum scan angle: " << get_minimum_scan_angle() << std::endl;
  std::cout << "maximum scan angle: " << get_maximum_scan_angle() << std::endl;
  std::cout << "angle increment: " << get_angle_increment() << std::endl;
  std::cout << "minimum scan range: " << get_minimum_scan_range() << std::endl;
  std::cout << "maximum scan range: " << get_maximum_scan_range() << std::endl;
  // ------------------------ //
  std::cout << "Press enter to show the scan values for all angles by index."
            << std::endl;
  std::cin.get();
  std::vector<double> scan_ranges = get_all_scan_ranges();
  for (long unsigned i = 0; i < scan_ranges.size(); i++) {
    std::cout << i << ": " << scan_ranges[i] << std::endl;
  }
  std::cout << "Press enter to show scan range values for important directions."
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

//~//~// finish your function definitions before this line //~//~//
void sample_move(double linear, double angular) {
  // sample function to move the robot
  // this function can be deleted later!
  // access global variable robot_interface
  robot_interface->linear_velocity = linear;
  robot_interface->angular_velocity = angular;
}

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
  // std::shared_ptr<RobotInterface>
  robot_interface = std::make_shared<RobotInterface>();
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
    print_velocities();
    move_robot_front(1.000);
    sleep_ms(1000);
    print_velocities();
    stop_robot();
    print_velocities();
    move_robot_back(1.000);
    sleep_ms(1000);
    print_velocities();
    stop_robot();
    turn_robot_left(2.000);
    sleep_ms(1000);
    print_velocities();
    stop_robot();
    turn_robot_right(2.000);
    sleep_ms(1000);
    print_velocities();
    stop_robot();
    timed_move_front(1.000, 1);
    timed_move_back(1.000, 1);
    timed_turn_left(1.000, 1);
    timed_turn_right(1.000, 1);
    move_distance_front(1.000, 10);
    move_distance_back(1.000, 10);
    turn_angle_left(1.000, 10);
    turn_angle_right(1.000, 10);
    std::cout << "minimum scan angle: " << get_minimum_scan_angle()
              << std::endl;
    std::cout << "maximum scan angle: " << get_maximum_scan_angle()
              << std::endl;
    std::cout << "angle increment: " << get_angle_increment() << std::endl;
    std::cout << "minimum scan range: " << get_minimum_scan_range()
              << std::endl;
    std::cout << "maximum scan range: " << get_maximum_scan_range()
              << std::endl;
    std::vector<double> scan_ranges = get_all_scan_ranges();
    std::cout << "Scan ranges: " << std::endl;
    for (double scan_range : scan_ranges) {
      std::cout << scan_range << std::endl;
    }
    std::cout << "Scan range of 1.0: " << get_scan_range_by_index(1)
              << std::endl;
    std::cout << "Front scan range: " << get_front_scan_range() << std::endl;
    std::cout << "Back scan range: " << get_back_scan_range() << std::endl;
    std::cout << "Left scan range: " << get_left_scan_range() << std::endl;
    std::cout << "Right scan range: " << get_right_scan_range() << std::endl;
    std::map<int, double> positions = get_current_position();
    std::cout << "Positions:" << std::endl;
    for (int i = 1; i < 4; i++) {
      std::cout << positions[i] << std::endl;
    }
    std::map<int, double> orientations = get_current_orientation();
    std::cout << "Orientations:" << std::endl;
    for (int i = 1; i < 4; i++) {
      std::cout << orientations[i] << std::endl;
    }
    std::map<int, double> positions_2 = get_current_position();
    double distance = get_euclidean_distance(positions, positions_2);
    std::cout << "Distance: " << distance << std::endl;
    std::map<int, double> angular_velocities = get_angular_velocities();
    std::cout << "Angular velocities:" << std::endl;
    for (int i = 1; i < 4; i++) {
      std::cout << angular_velocities[i] << std::endl;
    }
    std::map<int, double> linear_acceleration = get_linear_acceleration();
    std::cout << "Linear acceleration:" << std::endl;
    for (int i = 1; i < 4; i++) {
      std::cout << linear_acceleration[i] << std::endl;
    }
    stop_robot();

    /*
        //~//~// write code here to run only once //~//~//
        sample_move(0.500, 0.000);
        sleep_ms(1000);
        sample_move(0.000, 0.000);
        sleep_ms(1000);

        //~//~// write code here to run continuously //~//~//
        while (true) {
          sample_move(0.100, 0.000);
          sleep_ms(1000);
          sample_move(0.000, 0.000);
          sleep_ms(1000);
        }
        */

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
