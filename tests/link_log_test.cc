#include "io/link_log.hpp"
#include <cassert>

int main() {
    IO::LinkLog chassis, gimbal;
    const auto start = IO::LinkLog::Clock::now();
    assert(!chassis.received(start));
    assert(!chassis.timed_out(start + std::chrono::milliseconds(500)));
    assert(chassis.timed_out(start + std::chrono::seconds(2)));
    assert(!chassis.failed());
    assert(gimbal.failed());
    assert(!gimbal.failed());
    assert(chassis.received(start + std::chrono::seconds(3)));
    assert(!chassis.received(start + std::chrono::seconds(3)));
    assert(chassis.failed());
    assert(gimbal.received(start + std::chrono::seconds(3)));
}
