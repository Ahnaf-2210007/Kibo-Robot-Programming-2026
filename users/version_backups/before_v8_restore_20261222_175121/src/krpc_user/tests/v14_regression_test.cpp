#include "../include/rotation_coordinator.h"
#include "../include/terminal_capture.h"
#include "../include/stopping_envelope.h"
#include "../include/motion_profiles.h"
#include <cassert>
#include <cmath>
using namespace wrench_control;
int main(){
    const auto start=transitStep(0,.18,.18,.025,.015,.3,3);
    assert(std::abs(start.acceleration-.025)<1e-9 && start.velocity>0);
    const auto cruise=transitStep(.18,.18,.18,.025,.015,.3,3);
    assert(std::abs(cruise.acceleration)<1e-9);
    const auto brake=transitStep(.12,.11,.18,.025,.015,.3,.48);
    assert(std::abs(brake.acceleration+.015)<1e-9 && brake.velocity<.12);
    double rest=arrivalTime(3,0,.18,.025,.015);
    assert(std::abs(rest-(3/.18+.18/(2*.025)+.18/(2*.015)))<1e-9);
    assert(arrivalTime(3,.12,.18,.025,.015)<rest);
    assert(arrivalTime(3,-.12,.18,.025,.015)>rest);
    assert(std::abs(arrivalTime(.48,.12,.18,.025,.015)-8)<1e-8);
    assert(arrivalTime(.01,.12,.18,.025,.015)>8);
    assert(std::isfinite(arrivalTime(3,.25,.18,.025,.015)));
    Config c;TerminalCapture cap;RobotState s;s.position=tf::Vector3(.015,0,0);
    auto out=cap.control(s,tf::Vector3(0,0,0),c,.04,false,false,0,.02);
    assert(!out.capturing&&out.velocity.length()==0); // attitude still invalid
    auto low=stoppingEnvelope(.015,.004,.003,.0067,.45,.015,.01,3.216,.12);
    assert(low.active&&low.reserved_force<=3.216*.004/.20+1e-9);
    auto stationary=stoppingEnvelope(.015,0,.003,.0067,.45,.015,.01,3.216,.12);
    assert(!stationary.active);
    c.profile_verified=c.boundary_verified=true;c.speed=.20;c.braking=.020;c.acceleration=.028;
    s.valid=true;s.confidence=.9;
    assert(activeProfile(c,s,.1).braking==.020);
    assert(activeProfile(c,s,2,.5).acceleration<=.12*.5/3.216+1e-9);
}
