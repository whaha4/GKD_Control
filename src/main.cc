#include <csignal>
#include <user_lib.hpp>
#include "robot_controller.hpp"
#include "utils.hpp"

#ifdef CONFIG_BUBIN
static void bubin_signal_handler(int) {
    Robot::bubin_stop_requested = true;
}
#endif

int main(int argc, char **argv) {
#ifdef CONFIG_BUBIN
    std::signal(SIGINT, bubin_signal_handler);
    std::signal(SIGTERM, bubin_signal_handler);
#ifdef SIGHUP
    std::signal(SIGHUP, bubin_signal_handler);
#endif
#endif
    Robot::Robot_ctrl robot;

    robot.load_hardware();

    robot.start_init();
    robot.init_join();
    LOG_INFO("init finished!\n");

    robot.robot_set->set_mode(Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL);

    robot.start();
    robot.join();

    return 0;
}
