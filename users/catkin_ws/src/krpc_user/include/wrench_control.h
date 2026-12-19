#pragma once
#include <tf/transform_datatypes.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wrench_control {
struct Config {
    double mass=3.216, force=0.12, torque=0.006, speed=0.18, rate=0.35;
    double braking=0.025, angular_braking=0.12;
    double position_gain=0.65, velocity_gain=1.6, attitude_gain=1.2, rate_gain=0.04;
    void validate() const {
        for (double x : {mass,force,torque,speed,rate,braking,angular_braking,
                         position_gain,velocity_gain,attitude_gain,rate_gain})
            if (!std::isfinite(x) || x<=0) throw std::runtime_error("Invalid wrench parameter");
        if (mass*braking>force) throw std::runtime_error("Braking acceleration exceeds force/mass");
    }
};
inline tf::Vector3 bounded(tf::Vector3 v, double limit) {
    const double n=v.length();
    return n>limit ? v*(limit/n) : v;
}
inline tf::Vector3 rotationVector(tf::Quaternion q) {
    q.normalize();
    if (q.w()<0) q=tf::Quaternion(-q.x(),-q.y(),-q.z(),-q.w());
    tf::Vector3 axis(q.x(),q.y(),q.z());
    const double n=axis.length();
    return n<1e-9 ? axis*2 : axis*(2*std::atan2(n,q.w())/n);
}
inline double motionTime(double distance, double speed, double acceleration) {
    return distance<=speed*speed/acceleration ? 2*std::sqrt(distance/acceleration)
                                             : distance/speed+speed/acceleration;
}
struct Output { tf::Vector3 force, torque; };
class Controller {
    bool observed_=false, ready_=false;
    double previous_stamp_=0;
    tf::Vector3 previous_position_, velocity_{0,0,0}, angular_world_{0,0,0};
    tf::Quaternion previous_attitude_;
public:
    // Pose derivatives avoid assuming undocumented Navigation.twist coordinate frames.
    void observe(const tf::Vector3& p, const tf::Quaternion& q, double stamp) {
        if (observed_) {
            const double dt=stamp-previous_stamp_;
            if (dt<=0) throw std::runtime_error("Non-increasing navigation timestamp");
            if (dt>0.3) throw std::runtime_error("Navigation sample gap during wrench control");
            const double alpha=dt/(0.10+dt);
            const tf::Vector3 raw_velocity=(p-previous_position_)/dt;
            const tf::Vector3 raw_angular=rotationVector(q*previous_attitude_.inverse())/dt;
            velocity_=velocity_*(1-alpha)+raw_velocity*alpha;
            angular_world_=angular_world_*(1-alpha)+raw_angular*alpha;
            ready_=true;
        }
        previous_position_=p;
        previous_attitude_=q;
        previous_stamp_=stamp;
        observed_=true;
    }
    Output command(const tf::Vector3& p, const tf::Quaternion& q,
                   const tf::Vector3& target, const tf::Quaternion& attitude, const Config& c) const {
        if (!ready_) return {tf::Vector3(0,0,0),tf::Vector3(0,0,0)};
        const tf::Vector3 error=target-p;
        const double distance=error.length();
        // Account for feedback delay in both braking envelopes.
        const double delay=0.20;
        const double vmax=std::min(c.speed,std::sqrt(2*c.braking*distance+c.braking*c.braking*delay*delay)-c.braking*delay);
        const tf::Vector3 reference=bounded(error*c.position_gain,std::max(0.0,vmax));
        tf::Vector3 force=tf::quatRotate(q.inverse(),(reference-velocity_)*(c.mass*c.velocity_gain));
        const tf::Vector3 angle=rotationVector(q.inverse()*attitude);
        const double amax=std::min(c.rate,std::sqrt(2*c.angular_braking*angle.length()+c.angular_braking*c.angular_braking*delay*delay)-c.angular_braking*delay);
        const tf::Vector3 omega=tf::quatRotate(q.inverse(),angular_world_);
        tf::Vector3 torque=(bounded(angle*c.attitude_gain,std::max(0.0,amax))-omega)*c.rate_gain;
        // Shared command budget, not an exact model of the eight-fan allocation.
        const double scale=std::max(1.0,force.length()/c.force+torque.length()/c.torque);
        force/=scale;
        torque/=scale;
        for (int i=0;i<3;++i)
            if (!std::isfinite(force[i]) || !std::isfinite(torque[i]))
                throw std::runtime_error("Non-finite wrench output");
        return {force,torque};
    }
};
}
