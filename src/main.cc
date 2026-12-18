#include <csignal>
#include <user_lib.hpp>
#include "robot_controller.hpp"
#include "utils.hpp"

#ifdef CONFIG_BUBIN
#include <cstdio>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

static void bubin_signal_handler(int) {
    Robot::bubin_stop_requested = true;
}
#endif

int main(int argc, char **argv) {
#ifdef CONFIG_BUBIN
    // 只允许一个 bubin 实例：两个进程同时开同一组 CAN/串口会互相抢帧、互相失能电机
    const char *lock_path = "/tmp/bubin_robot.lock";
    int lock_fd = ::open(lock_path, O_RDWR | O_CREAT, 0666);
    if (lock_fd < 0) {
        lock_fd = ::open(lock_path, O_RDONLY);
    }
    if (lock_fd >= 0) {
        ::fchmod(lock_fd, 0666);
        if (::flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
            std::fprintf(stderr,
                         "错误：已有 bubin 进程在运行（锁文件 %s 被占用），拒绝启动第二个实例。\n"
                         "请先确认/结束旧进程（pgrep -af bubin 或 sudo pkill -f release/bubin）。\n",
                         lock_path);
            std::fflush(stderr);
            return 2;
        }
    }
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
