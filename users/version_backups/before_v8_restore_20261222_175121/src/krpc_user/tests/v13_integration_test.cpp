#include "../include/calibrated_dynamics.h"
#include "../include/motion_profiles.h"
#include "../include/stopping_envelope.h"
#include "../include/wrench_control.h"
#include <cassert>
#include <limits>
using namespace wrench_control;
int main(){
    Calibration cal;assert(!cal.valid());cal.schema=1;cal.samples=200;cal.validation_samples=100;
    cal.verified=cal.limits_verified=cal.wrench_verified=true;cal.source="training-run";cal.validation="independent-run";
    cal.mass=3.216;cal.mass_uncertainty=.05;cal.acceleration=.028;cal.braking=.020;cal.speed=.20;cal.delay=.35;cal.error=.002;
    cal.directional_braking.assign(12,.020);cal.directional_samples.assign(12,30);assert(cal.valid());
    cal.directional_braking[3]=.019;assert(!cal.valid());cal.directional_braking[3]=.020;
    cal.validation=cal.source;assert(!cal.valid());cal.validation="independent-run";
    cal.delay=std::numeric_limits<double>::quiet_NaN();assert(!cal.valid());
    Config c;c.profile_verified=c.boundary_verified=true;c.speed=.20;c.acceleration=.028;c.braking=.020;c.validate();
    RobotState s;s.valid=true;s.confidence=.9;s.navigation_age=.02;
    assert(activeProfile(c,s,2).speed==.20);s.confidence=.3;assert(activeProfile(c,s,2).speed==.18);
    s.confidence=.9;s.navigation_age=.3;assert(activeProfile(c,s,2).speed==.18);
    auto r=stoppingEnvelope(.025,.008,.003,.006,.75,.015,.009,3.216,.12);
    assert(r.reference_speed<=r.safe_speed&&r.reserved_force<=.12);
    Controller ctl;tf::Quaternion q(0,0,0,1);tf::Vector3 z(0,0,0);flight_envelope::Envelope env;
    for(int i=0;i<30;++i)ctl.observe(z,q,i*.02,c,z,z,false);
    auto out=ctl.command(z,q,tf::Vector3(2,0,0),q,c,.60,false,false,false,false,.04,env);
    assert(std::abs(out.reference_acceleration.length()-.028)<1e-6);
    assert(std::abs(out.force.length()-c.mass*.028)<1e-6);
    assert(out.active_speed==.20);assert(out.force_budget+out.torque_budget<=1+1e-9);
}
