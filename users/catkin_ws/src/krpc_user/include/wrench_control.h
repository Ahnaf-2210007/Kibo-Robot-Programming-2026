#pragma once
#include <tf/transform_datatypes.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wrench_control {
enum class Mode { Transit, Brake, Approach, Hold, Recover, Emergency };
inline const char* modeName(Mode m) {
    switch(m) {
        case Mode::Transit: return "TRANSIT";
        case Mode::Brake: return "BRAKE";
        case Mode::Approach: return "APPROACH";
        case Mode::Hold: return "HOLD";
        case Mode::Recover: return "RECOVER";
        default: return "EMERGENCY";
    }
}
struct Config {
    double mass=3.216, force=0.12, torque=0.006, speed=0.18, rate=0.35;
    double braking=0.015, angular_braking=0.08;
    double position_gain=0.65, velocity_gain=1.6, attitude_gain=1.2, rate_gain=0.04;
    double delay=0.30, stop_margin=0.04, approach_speed=0.06, approach_radius=0.30;
    void validate() const {
        for (double x : {mass,force,torque,speed,rate,braking,angular_braking,
                         position_gain,velocity_gain,attitude_gain,rate_gain,
                         delay,stop_margin,approach_speed,approach_radius})
            if (!std::isfinite(x) || x<=0) throw std::runtime_error("Invalid wrench parameter");
        if (mass*braking>force || approach_speed>speed)
            throw std::runtime_error("Inconsistent wrench limits");
    }
};
inline tf::Vector3 bounded(tf::Vector3 v, double limit) {
    const double n=v.length();
    return n>limit && n>0 ? v*(std::max(0.0,limit)/n) : v;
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
inline double stoppingDistance(double speed, const Config& c) {
    speed=std::max(0.0,speed);
    return speed*speed/(2*c.braking)+speed*c.delay+c.stop_margin;
}
struct Output {
    tf::Vector3 force{0,0,0}, torque{0,0,0};
    tf::Vector3 requested_force{0,0,0}, requested_torque{0,0,0}, reference{0,0,0};
    Mode mode=Mode::Recover;
    double distance=0, stopping=0, closing=0, lateral=0, force_scale=1, torque_scale=1;
};
class Controller {
    bool observed_=false;
    int fresh_samples_=0;
    double previous_stamp_=0;
    tf::Vector3 previous_position_, velocity_{0,0,0}, angular_world_{0,0,0};
    tf::Quaternion previous_attitude_;
    Mode mode_=Mode::Recover;
public:
    const tf::Vector3& velocity() const { return velocity_; }
    const tf::Vector3& angularVelocity() const { return angular_world_; }
    bool ready() const { return fresh_samples_>=4; }
    void newTarget() { mode_=Mode::Transit; }
    // Duplicate timestamps never feed a derivative. A gap reseeds position but
    // preserves bounded prior velocity for fresh-feedback braking on reacquisition.
    bool observe(const tf::Vector3& p, const tf::Quaternion& q, double stamp) {
        if (observed_) {
            const double dt=stamp-previous_stamp_;
            if (dt<=0) return false;
            if (dt>0.30) {
                fresh_samples_=0;
            } else {
                const tf::Vector3 v=(p-previous_position_)/dt;
                const tf::Vector3 w=rotationVector(q*previous_attitude_.inverse())/dt;
                if (v.length()>1.0 || w.length()>3.0) {
                    fresh_samples_=0;
                    previous_position_=p; previous_attitude_=q; previous_stamp_=stamp;
                    return false;
                }
                const double alpha=dt/(0.10+dt);
                velocity_=velocity_*(1-alpha)+v*alpha;
                angular_world_=angular_world_*(1-alpha)+w*alpha;
                fresh_samples_=std::min(100,fresh_samples_+1);
            }
        }
        previous_position_=p; previous_attitude_=q; previous_stamp_=stamp;
        observed_=true;
        return true;
    }
    Output command(const tf::Vector3& p, const tf::Quaternion& q,
                   const tf::Vector3& target, const tf::Quaternion& attitude,
                   const Config& c, bool hold=false, bool recover=false, bool emergency=false) {
        Output out;
        const tf::Vector3 error=target-p;
        out.distance=error.length();
        const tf::Vector3 direction=out.distance>1e-8 ? error/out.distance : tf::Vector3(0,0,0);
        out.closing=velocity_.dot(direction);
        out.lateral=(velocity_-direction*out.closing).length();
        out.stopping=stoppingDistance(std::max(0.0,out.closing),c);
        const tf::Vector3 omega=tf::quatRotate(q.inverse(),angular_world_);
        const tf::Vector3 angle=rotationVector(q.inverse()*attitude);
        const bool overspeed=velocity_.length()>c.speed*1.02;
        const bool angular_brake=omega.length()>c.rate ||
            (omega.length()>0.08 && omega.length()*omega.length()/(2*c.angular_braking)+omega.length()*c.delay>angle.length());
        const bool critical=(out.closing>0.025 && out.stopping>=out.distance) || overspeed ||
            (out.distance<0.30 && out.lateral>0.04) ||
            (out.distance<0.50 && out.closing < -0.025);
        if (emergency) mode_=Mode::Emergency;
        else if (recover || !ready()) mode_=Mode::Recover;
        else if (critical || (mode_==Mode::Brake && velocity_.length()>0.025 && out.stopping>0.65*out.distance)) mode_=Mode::Brake;
        else if (hold || (out.distance<0.04 && velocity_.length()<0.025 && angle.length()<0.15)) mode_=Mode::Hold;
        else if (out.distance<c.approach_radius) mode_=Mode::Approach;
        else mode_=Mode::Transit;
        out.mode=mode_;
        const bool braking=mode_==Mode::Brake || mode_==Mode::Recover || mode_==Mode::Emergency;
        tf::Vector3 world_force;
        if (braking) {
            // Oppose all velocity components, including lateral drift.
            world_force=bounded(-velocity_*(c.force/0.025),c.force);
        } else {
            const double allowed=std::sqrt(2*c.braking*out.distance+c.braking*c.braking*c.delay*c.delay)-c.braking*c.delay;
            const double phase_limit=mode_==Mode::Transit ? c.speed : c.approach_speed;
            const double gain=mode_==Mode::Hold ? 0.45 : c.position_gain;
            out.reference=bounded(error*gain,std::min(phase_limit,std::max(0.0,allowed)));
            const double damping=mode_==Mode::Transit ? c.velocity_gain : c.velocity_gain*1.25;
            world_force=(out.reference-velocity_)*(c.mass*damping);
        }
        out.requested_force=tf::quatRotate(q.inverse(),world_force);
        const double allowed_rate=std::sqrt(2*c.angular_braking*angle.length()+c.angular_braking*c.angular_braking*c.delay*c.delay)-c.angular_braking*c.delay;
        tf::Vector3 rate_reference=bounded(angle*c.attitude_gain,std::min(c.rate,std::max(0.0,allowed_rate)));
        if (angular_brake || braking) rate_reference=tf::Vector3(0,0,0);
        out.requested_torque=(rate_reference-omega)*c.rate_gain;
        // Preserve the V7 normalized budget, but reserve braking authority first.
        // This is a command limiter, not a certified fan allocation model.
        if (braking) {
            const double reserve=angular_brake ? 0.20 : 0.05;
            out.force=bounded(out.requested_force,c.force*(1-reserve));
            out.torque=bounded(out.requested_torque,c.torque*std::max(0.0,1-out.force.length()/c.force));
        } else if (angular_brake) {
            out.torque=bounded(out.requested_torque,c.torque*0.80);
            out.force=bounded(out.requested_force,c.force*std::max(0.0,1-out.torque.length()/c.torque));
        } else {
            const double scale=std::max(1.0,out.requested_force.length()/c.force+out.requested_torque.length()/c.torque);
            out.force=out.requested_force/scale; out.torque=out.requested_torque/scale;
        }
        out.force_scale=out.requested_force.length()>1e-12 ? out.force.length()/out.requested_force.length() : 1;
        out.torque_scale=out.requested_torque.length()>1e-12 ? out.torque.length()/out.requested_torque.length() : 1;
        for (int i=0;i<3;++i)
            if (!std::isfinite(out.force[i]) || !std::isfinite(out.torque[i]))
                throw std::runtime_error("Non-finite wrench output");
        return out;
    }
};
}
