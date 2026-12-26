#include "robot_controller.hpp"

int main() {
    Robot::Robot_ctrl robot;

    robot.load_hardware();

    robot.start_init();
    robot.init_join();

    robot.robot_set->set_mode(Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL);

    robot.start();
    robot.join();

    return 0;
}
