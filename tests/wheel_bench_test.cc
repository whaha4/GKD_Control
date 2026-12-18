#include <cassert>
#include "chassis/wheel_bench.hpp"

int main() {
    using namespace std::chrono_literals;
    Chassis::WheelBench b;
    const auto now = Chassis::WheelBench::Clock::now();
    const char *start = "WHEEL 1.0 3 -0.25 1500";
    auto send = [&](const std::string &line) { return b.command(line, now, 1.03, .7f); };
    assert(send(start) == "ERR bench disabled\n");
    b.enabled = true;
    assert(send(start) == "ERR interlock\n");
    b.update(now, true, .7f);
    for (auto s : {"WHEEL 1 4 0.2 500", "WHEEL 1 0 nan 500", "WHEEL 1 0 1 500",
                   "WHEEL 1 0 0.1 15000", "WHEEL 1 1 0 200", "WHEEL 0.5 1 0.1 200",
                   "WHEEL 2 1 0.1 200", "WHEEL 1 1 0.1 500 extra", "WKEEP 1"})
        assert(send(s).starts_with("ERR") && b.wheel == -1);
    assert(send(start) == "OK WHEEL\n" && b.wheel == 3 && b.speed == -.25f);
    assert(send(start) == "ERR busy\n");
    b.update(now + 299ms, true, .7f);
    assert(b.wheel == 3);
    assert(b.command("WKEEP 1.32", now + 300ms, 1.33, .7f) == "ERR inactive\n");
    assert(b.wheel == -1 && b.speed == 0);
    assert(send(start) == "OK WHEEL\n");
    b.update(now + 1ms, false, .7f);
    assert(b.wheel == -1);
    b.update(now, true, .7f);
    assert(send(start) == "OK WHEEL\n");
    b.update(now + 1ms, true, .2f);
    assert(b.wheel == -1);
    assert(send("WHEEL 1 0 0.2 400") == "OK WHEEL\n");
    assert(b.command("WKEEP 1.2", now + 200ms, 1.23, .7f) == "OK WKEEP\n");
    b.update(now + 399ms, true, .7f);
    assert(b.wheel == 0);
    b.update(now + 400ms, true, .7f);
    assert(b.wheel == -1);
    assert(send(start) == "OK WHEEL\n");
    assert(send("WSTOP") == "OK WSTOP\n" && b.wheel == -1);
}
