#pragma once
#include "trajectory_generator.h"
namespace wrench_control {
// Minimum 1-D bounded acceleration travel time, signed initial speed, zero final
// speed. Reverse and overspeed cases brake first, accounting for distance traveled.
inline double arrivalTime(double d,double v,double vmax,double a,double b){
    if(!std::isfinite(d)||!std::isfinite(v)||d<0||vmax<=0||a<=0||b<=0)throw std::runtime_error("Invalid arrival input");
    if(v<0)return -v/a+arrivalTime(d+v*v/(2*a),0,vmax,a,b);
    const double stop=v*v/(2*b);
    if(stop>d+1e-9)return v/b+arrivalTime(stop-d,0,vmax,a,b);
    double prefix=0;
    if(v>vmax){prefix=(v-vmax)/b;d-=(v*v-vmax*vmax)/(2*b);v=vmax;}
    const double peak=std::sqrt(std::max(0.0,(2*a*b*d+b*v*v)/(a+b)));
    if(peak<=vmax)return prefix+std::max(0.0,peak-v)/a+peak/b;
    const double ramp=(vmax*vmax-v*v)/(2*a)+vmax*vmax/(2*b);
    return prefix+(vmax-v)/a+vmax/b+std::max(0.0,d-ramp)/vmax;
}
struct Arrival {double linear=0,angular=0,force_weight=1,torque_weight=1;};
inline Arrival arrival(double distance,double closing,double angle,double angular_closing,const Config& c){
    Arrival r;r.linear=arrivalTime(distance,closing,c.speed,c.acceleration,c.braking)+c.delay;
    r.angular=arrivalTime(angle,angular_closing,c.rate,c.angular_acceleration,c.angular_braking);
    // Compare three allocations under the conservative shared wrench budget.
    double best=1e30,share=.5;
    for(double fraction:{.3,.5,.7}){
        double linear=arrivalTime(distance,closing,c.speed,c.acceleration*fraction,c.braking)+c.delay;
        double angular=arrivalTime(angle,angular_closing,c.rate,c.angular_acceleration*(1-fraction),c.angular_braking);
        double cost=std::max(linear,angular);
        if(cost<best){best=cost;share=fraction;}
    }
    r.force_weight=1+6*share;r.torque_weight=1+6*(1-share);return r;
}
}
