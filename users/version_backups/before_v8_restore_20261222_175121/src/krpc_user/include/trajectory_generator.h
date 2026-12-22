#pragma once
#include "robot_state.h"
namespace wrench_control {
struct LinearReference {tf::Vector3 position{0,0,0},velocity{0,0,0},acceleration{0,0,0};double remaining_time=0;bool braking=false,terminal=false;};
struct TransitStep {
    double velocity, acceleration;
    const char* phase;
};

// Sample the next command from measured closing speed. The stopping envelope
// already accounts for delay, uncertainty and clearance. Look ahead one control
// interval to begin the braking ramp before the mandatory guard intervenes.
inline TransitStep transitStep(double closing, double safeSpeed, double cruise,
                               double acceleration, double braking, double horizon, double distance) {
    // Nonzero initial-speed triangular profile, clipped to cruise speed.
    // Sample across switches when the peak or braking point falls inside the horizon.
    const double peak = std::min(cruise,std::sqrt((2*acceleration*braking*distance+
                                    braking*closing*closing)/(acceleration+braking)));
    const double rampTime = std::max(0.0,(peak-closing)/acceleration);
    const double rampDistance = (peak+closing)*rampTime/2;
    const double cruiseTime = std::max(0.0,distance-rampDistance-peak*peak/(2*braking))/
                              std::max(1e-8,peak);
    double sampled = closing+acceleration*std::min(horizon,rampTime);
    if(closing>peak || (closing>0 && closing*closing>=2*braking*distance))
        sampled=std::max(0.0,closing-braking*horizon);
    else if(horizon>rampTime+cruiseTime)
        sampled=std::max(0.0,peak-braking*(horizon-rampTime-cruiseTime));
    const double target = std::min(sampled, safeSpeed);
    const double next = closing + std::max(-braking*horizon,
                            std::min(acceleration*horizon, target-closing));
    const double feedforward = (next-closing)/horizon;
    return {next,feedforward,feedforward < -1e-6 ? "planned_brake" :
                             feedforward > 1e-6 ? "accelerate" : "cruise"};
}

class ScalarProfile {
    double distance_=0,ta_=0,tb_=0,tc_=0,peak_=0,af_=0,ab_=0;
public:
    double duration=0;
    void plan(double d,double vmax,double af,double ab){distance_=d;af_=af;ab_=ab;if(d<1e-9){duration=0;peak_=ta_=tb_=tc_=0;return;}
        peak_=std::min(vmax,std::sqrt(2*d*af*ab/(af+ab)));ta_=peak_/af;tb_=peak_/ab;
        tc_=std::max(0.0,(d-peak_*peak_/(2*af)-peak_*peak_/(2*ab))/peak_);duration=ta_+tc_+tb_;}
    void sample(double t,double stretched,double& x,double& v,double& a,bool& braking)const{
        if(duration<1e-9||t>=stretched){x=distance_;v=a=0;braking=false;return;}
        double factor=std::max(1.0,stretched/duration),u=std::max(0.0,t)/factor;
        if(u<ta_){a=af_;v=a*u;x=0.5*a*u*u;braking=false;}
        else if(u<ta_+tc_){a=0;v=peak_;x=0.5*peak_*ta_+peak_*(u-ta_);braking=false;}
        else {double rem=duration-u;a=-ab_;v=ab_*rem;x=distance_-0.5*ab_*rem*rem;braking=true;}
        v/=factor;a/=factor*factor;
    }
};
class LinearTrajectory {
    tf::Vector3 origin_{0,0,0},initial_velocity_{0,0,0},handoff_{0,0,0},direction_{0,0,0};
    ScalarProfile profile_;
    double prefix_=0,total_=0;
public:
    double minimum_time=0;
    void plan(const RobotState& s,const tf::Vector3& target,const Config& c,const DynamicsModel& m,double handoff_acceleration){
        origin_=s.position;initial_velocity_=s.velocity_world;
        prefix_=initial_velocity_.length()/handoff_acceleration;
        handoff_=origin_+initial_velocity_*(0.5*prefix_);
        tf::Vector3 delta=target-handoff_;double d=delta.length();direction_=d>1e-9?delta/d:tf::Vector3(0,0,0);
        profile_.plan(d,c.speed,m.acceleration,m.safe_braking);minimum_time=prefix_+profile_.duration;total_=minimum_time;
    }
    void stretch(double t){total_=std::max(t,minimum_time);}
    LinearReference sample(double t)const{
        LinearReference r;r.remaining_time=std::max(0.0,total_-t);
        if(t<prefix_&&prefix_>1e-6){r.acceleration=-initial_velocity_/prefix_;r.velocity=initial_velocity_+r.acceleration*t;r.position=origin_+initial_velocity_*t+r.acceleration*(0.5*t*t);r.braking=true;return r;}
        double x,v,a;profile_.sample(t-prefix_,total_-prefix_,x,v,a,r.braking);
        r.position=handoff_+direction_*x;r.velocity=direction_*v;r.acceleration=direction_*a;r.terminal=t>=total_;return r;
    }
};
}
