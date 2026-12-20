#pragma once
#include <tf/transform_datatypes.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace wrench_control {
enum class Mode { Transit, Brake, Approach, Hold, Recover, Emergency };
inline const char* modeName(Mode m) {
    switch(m) {
        case Mode::Transit:return "TRANSIT"; case Mode::Brake:return "BRAKE";
        case Mode::Approach:return "APPROACH"; case Mode::Hold:return "HOLD";
        case Mode::Recover:return "RECOVER"; default:return "EMERGENCY";
    }
}
struct Config {
    double mass=3.216,force=0.12,torque=0.006,speed=0.18,rate=0.35;
    double braking=0.015,angular_braking=0.08;
    double position_gain=0.65,velocity_gain=1.6,attitude_gain=1.2,rate_gain=0.04;
    double delay=0.30,stop_margin=0.04,approach_speed=0.06,approach_radius=0.30;
    double dwell=0.45,gain_time=0.30,estimator_window=0.14,estimator_filter=0.08;
    double fusion_weight=0.65,linear_innovation=0.06,angular_innovation=0.15;
    double force_slew=0.30,torque_slew=0.015;
    bool fuse_navigation=false;
    bool angular_inertia_verified=false;
    tf::Vector3 inertia{0,0,0};
    void validate() const {
        for(double x:{mass,force,torque,speed,rate,braking,angular_braking,position_gain,
            velocity_gain,attitude_gain,rate_gain,delay,stop_margin,approach_speed,approach_radius,
            dwell,gain_time,estimator_window,estimator_filter,linear_innovation,angular_innovation,force_slew,torque_slew})
            if(!std::isfinite(x)||x<=0) throw std::runtime_error("Invalid wrench parameter");
        if(mass*braking>force||approach_speed>speed||estimator_window>0.30||!std::isfinite(fusion_weight)||fusion_weight<0||fusion_weight>1)
            throw std::runtime_error("Inconsistent controller configuration");
        if(angular_inertia_verified) for(int i=0;i<3;++i)
            if(!std::isfinite(inertia[i])||inertia[i]<=0) throw std::runtime_error("Invalid verified principal inertia");
    }
};
inline tf::Vector3 bounded(tf::Vector3 v,double limit) {
    const double n=v.length();
    return n>limit&&n>0?v*(std::max(0.0,limit)/n):v;
}
inline tf::Vector3 rotationVector(tf::Quaternion q) {
    q.normalize(); if(q.w()<0) q=tf::Quaternion(-q.x(),-q.y(),-q.z(),-q.w());
    const tf::Vector3 axis(q.x(),q.y(),q.z()); const double n=axis.length();
    return n<1e-9?axis*2:axis*(2*std::atan2(n,q.w())/n);
}
inline tf::Quaternion rotationQuaternion(const tf::Vector3& v) {
    const double angle=v.length();
    return angle<1e-9?tf::Quaternion(0,0,0,1):tf::Quaternion(v/angle,angle);
}
inline double motionTime(double d,double v,double a) {
    return d<=v*v/a?2*std::sqrt(d/a):d/v+v/a;
}
inline double stoppingDistance(double v,const Config& c) {
    v=std::max(0.0,v); return v*v/(2*c.braking)+v*c.delay+c.stop_margin;
}

// Common scalar progress synchronizes rest-to-rest translation and shortest rotation.
// Both have zero terminal reference velocity. Scaling shares 80% of nominal
// acceleration authority, leaving command headroom for feedback correction.
struct Trajectory {
    tf::Vector3 origin{0,0,0},delta{0,0,0},rotation_world{0,0,0};
    tf::Quaternion attitude{0,0,0,1};
    double start=0,duration=0,ramp=0,peak=0;
    static double timing(double distance,double angle,const Config& c,double* ramp_out=nullptr,double* peak_out=nullptr) {
        if(distance<1e-6&&angle<1e-6) { if(ramp_out)*ramp_out=0; if(peak_out)*peak_out=0; return 0; }
        double v=1e9,a=1e9;
        if(distance>=1e-6) { v=std::min(v,c.speed/distance); a=std::min(a,0.8*c.braking/distance); }
        if(angle>=1e-6) { v=std::min(v,c.rate/angle); a=std::min(a,0.8*c.angular_braking/angle); }
        const double r=std::min(v/a,std::sqrt(1/a)),top=a*r;
        if(ramp_out)*ramp_out=r; if(peak_out)*peak_out=top;
        return 1/top+r;
    }
    void reset(const tf::Vector3& p,const tf::Quaternion& q,const tf::Vector3& target,const tf::Quaternion& goal,double now,const Config& c) {
        origin=p; delta=target-p; attitude=q;
        rotation_world=rotationVector(goal*q.inverse());
        start=now; duration=timing(delta.length(),rotation_world.length(),c,&ramp,&peak);
    }
    void sample(double now,double& progress,double& velocity,double& acceleration) const {
        const double t=std::max(0.0,now-start);
        if(duration<1e-8||t>=duration) { progress=1;velocity=0;acceleration=0;return; }
        const double a=peak/ramp;
        if(t<ramp) { acceleration=a;velocity=a*t;progress=0.5*a*t*t; }
        else if(t<duration-ramp) { acceleration=0;velocity=peak;progress=peak*(t-0.5*ramp); }
        else { const double left=duration-t; acceleration=-a;velocity=a*left;progress=1-0.5*a*left*left; }
    }
};
struct Output {
    tf::Vector3 force{0,0,0},torque{0,0,0},requested_force{0,0,0},requested_torque{0,0,0};
    tf::Vector3 reference{0,0,0},reference_position{0,0,0},reference_acceleration{0,0,0},reference_angular{0,0,0};
    Mode mode=Mode::Recover;
    double distance=0,stopping=0,closing=0,lateral=0,force_scale=1,torque_scale=1;
    double trajectory_time=0,trajectory_duration=0;
    bool safety_braking=false,fusion_used=false;
    unsigned transitions=0;
};
class Controller {
    struct Observation { double time;tf::Vector3 position;tf::Quaternion attitude; };
    std::deque<Observation> history_;
    tf::Vector3 velocity_{0,0,0},angular_{0,0,0};
    tf::Vector3 previous_force_world_{0,0,0},previous_torque_world_{0,0,0};
    int fresh_=0;
    double stamp_=0,last_command_=-1,mode_since_=-1,blend_=0,switch_speed_=0;
    double linear_disagreement_=0,angular_disagreement_=0;
    bool fusion_used_=false,pending_=true,safety_latched_=false,terminal_latched_=false;
    bool angular_brake_latched_=false;
    unsigned transitions_=0;
    Mode mode_=Mode::Recover;
    Trajectory trajectory_;
    void transition(Mode next,double now) {
        if(next!=mode_) { mode_=next;mode_since_=now;++transitions_; }
    }
public:
    const tf::Vector3& velocity() const { return velocity_; }
    const tf::Vector3& angularVelocity() const { return angular_; }
    double stamp() const { return stamp_; }
    bool ready() const { return fresh_>=4; }
    double linearDisagreement() const { return linear_disagreement_; }
    double angularDisagreement() const { return angular_disagreement_; }
    void newTarget() { pending_=true;safety_latched_=false;terminal_latched_=false; }
    bool observe(const tf::Vector3& p,const tf::Quaternion& q,double time,const Config& c,
                 const tf::Vector3& nav_world,const tf::Vector3& nav_angular_world,bool nav_verified) {
        if(!history_.empty()&&time<=stamp_) return false;
        const double dt=history_.empty()?0:time-stamp_;
        fusion_used_=false;
        if(dt>0.30) { history_.clear();fresh_=0;pending_=true; }
        if(!history_.empty()) {
            const auto& last=history_.back();
            if((p-last.position).length()/dt>1.0||rotationVector(q*last.attitude.inverse()).length()/dt>3.0) {
                history_.clear();history_.push_back({time,p,q});stamp_=time;fresh_=0;pending_=true;return false;
            }
        }
        history_.push_back({time,p,q});stamp_=time;
        while(history_.size()>2&&time-history_[1].time>c.estimator_window) history_.pop_front();
        if(history_.size()<2) return true;
        double mean=0,denominator=0;
        tf::Vector3 numerator(0,0,0),rotation_numerator(0,0,0);
        const auto base=history_.front();
        for(const auto& h:history_) mean+=h.time-base.time;
        mean/=history_.size();
        for(const auto& h:history_) {
            const double t=h.time-base.time-mean;
            denominator+=t*t;
            numerator+=(h.position-base.position)*t;
            rotation_numerator+=rotationVector(h.attitude*base.attitude.inverse())*t;
        }
        if(denominator<1e-10) return true;
        tf::Vector3 measured=numerator/denominator,measured_angular=rotation_numerator/denominator;
        linear_disagreement_=(nav_world-measured).length();angular_disagreement_=(nav_angular_world-measured_angular).length();
        if(nav_verified&&c.fuse_navigation&&linear_disagreement_<=c.linear_innovation&&angular_disagreement_<=c.angular_innovation) {
            measured=measured*(1-c.fusion_weight)+nav_world*c.fusion_weight;
            measured_angular=measured_angular*(1-c.fusion_weight)+nav_angular_world*c.fusion_weight;
            fusion_used_=true;
        }
        const double alpha=dt/(c.estimator_filter+dt);
        velocity_=velocity_*(1-alpha)+measured*alpha;
        angular_=angular_*(1-alpha)+measured_angular*alpha;
        fresh_=std::min(100,fresh_+1);return true;
    }
    Output command(const tf::Vector3& p,const tf::Quaternion& q,const tf::Vector3& target,const tf::Quaternion& attitude,
                   const Config& c,double now,bool goal=false,bool hold=false,bool recover=false,bool emergency=false) {
        Output out;
        const double dt=last_command_<0?0.02:std::max(0.001,std::min(0.1,now-last_command_));last_command_=now;
        switch_speed_+=(velocity_.length()-switch_speed_)*dt/(0.15+dt);
        const tf::Vector3 error=target-p;out.distance=error.length();
        const tf::Vector3 direction=out.distance>1e-8?error/out.distance:tf::Vector3(0,0,0);
        out.closing=velocity_.dot(direction);out.lateral=(velocity_-direction*out.closing).length();
        out.stopping=stoppingDistance(std::max(0.0,out.closing),c);
        const tf::Vector3 omega=tf::quatRotate(q.inverse(),angular_);
        const tf::Vector3 final_angle=rotationVector(q.inverse()*attitude);
        const bool critical=(out.closing>0.045&&out.stopping>1.05*out.distance)||velocity_.length()>c.speed*1.08||
            (out.distance<0.25&&out.lateral>0.06)||(out.distance<0.4&&out.closing < -0.045);
        if(critical) { safety_latched_=true;pending_=true;terminal_latched_=true; }
        if(emergency||recover||!ready()) pending_=true;
        if(emergency) transition(Mode::Emergency,now);
        else if(recover||!ready()) transition(Mode::Recover,now);
        else if(safety_latched_) {
            transition(Mode::Brake,now);
            if(!critical&&switch_speed_<0.022&&now-mode_since_>=c.dwell) {
                safety_latched_=false;transition(Mode::Approach,now);
            }
        } else {
            if(pending_) {
                // A new rest-to-rest reference is not started from significant residual motion.
                if(velocity_.length()>0.03||angular_.length()>0.06) transition(Mode::Recover,now);
                else { trajectory_.reset(p,q,target,attitude,now,c);pending_=false;transition(terminal_latched_?Mode::Approach:Mode::Transit,now); }
            }
            if(!pending_) {
                double progress,sv,sa;trajectory_.sample(now,progress,sv,sa);
                Mode desired=mode_;
                const bool settled=out.distance<(goal?0.025:0.035)&&switch_speed_<0.018&&final_angle.length()<0.10&&angular_.length()<0.025;
                if(mode_==Mode::Hold) {
                    if(out.distance>0.065||switch_speed_>0.04||final_angle.length()>0.20) desired=Mode::Approach;
                } else if(hold||settled) desired=Mode::Hold;
                else if(progress>=1||terminal_latched_) desired=Mode::Approach;
                else if(sa<0) desired=Mode::Brake;
                else desired=Mode::Transit;
                if(now-mode_since_>=c.dwell) transition(desired,now);
            }
        }
        const bool stop=safety_latched_||mode_==Mode::Recover||mode_==Mode::Emergency;
        out.mode=mode_;out.safety_braking=stop;out.fusion_used=fusion_used_;out.transitions=transitions_;
        out.trajectory_time=pending_?0:std::max(0.0,now-trajectory_.start);out.trajectory_duration=trajectory_.duration;
        double progress=1,sv=0,sa=0;
        if(!pending_&&!stop) trajectory_.sample(now,progress,sv,sa);
        if(!stop&&(hold||mode_==Mode::Hold)) { progress=1;sv=0;sa=0; }
        out.reference_position=(!pending_&&!stop)?trajectory_.origin+trajectory_.delta*progress:target;
        tf::Quaternion reference_attitude=(!pending_&&!stop)?rotationQuaternion(trajectory_.rotation_world*progress)*trajectory_.attitude:attitude;
        const double desired_blend=(mode_==Mode::Approach||mode_==Mode::Hold||(goal&&progress>0.8))?1:0;
        blend_+=(desired_blend-blend_)*std::min(1.0,dt/c.gain_time);
        const double position_gain=c.position_gain*(1-blend_)+(goal?0.50:0.55)*blend_;
        const double damping=c.velocity_gain*(1+0.25*blend_);
        tf::Vector3 world_force;
        if(stop) world_force=bounded(-velocity_*(c.force/0.025),c.force);
        else {
            const double allowed=std::max(0.0,std::sqrt(2*c.braking*out.distance+c.braking*c.braking*c.delay*c.delay)-c.braking*c.delay);
            const double cap=(mode_==Mode::Approach||mode_==Mode::Hold)?(goal?0.045:c.approach_speed):c.speed;
            const tf::Vector3 feed_velocity=trajectory_.delta*sv;
            out.reference=bounded(feed_velocity+(out.reference_position-p)*position_gain,std::min(cap,allowed));
            // Suppress acceleration feedforward when a velocity safety cap is active.
            if((feed_velocity+(out.reference_position-p)*position_gain).length()<=std::min(cap,allowed)+1e-6)
                out.reference_acceleration=trajectory_.delta*sa;
            world_force=(out.reference_acceleration+(out.reference-velocity_)*damping)*c.mass;
        }
        out.requested_force=tf::quatRotate(q.inverse(),world_force);
        const tf::Vector3 angle=rotationVector(q.inverse()*reference_attitude);
        const double omega_stop=omega.length()*omega.length()/(2*c.angular_braking)+omega.length()*c.delay;
        if(omega.length()>c.rate*1.05||(omega.length()>0.10&&omega_stop>1.15*final_angle.length())) angular_brake_latched_=true;
        else if(omega.length()<0.045) angular_brake_latched_=false;
        const double allowed_rate=std::max(0.0,std::sqrt(2*c.angular_braking*final_angle.length()+c.angular_braking*c.angular_braking*c.delay*c.delay)-c.angular_braking*c.delay);
        out.reference_angular=bounded(tf::quatRotate(q.inverse(),trajectory_.rotation_world*sv)+angle*c.attitude_gain,std::min(c.rate,allowed_rate));
        if(stop||angular_brake_latched_) out.reference_angular=tf::Vector3(0,0,0);
        out.requested_torque=(out.reference_angular-omega)*c.rate_gain;
        if(c.angular_inertia_verified&&!stop&&!angular_brake_latched_) {
            const tf::Vector3 alpha=tf::quatRotate(q.inverse(),trajectory_.rotation_world*sa);
            const tf::Vector3 iw(c.inertia.x()*omega.x(),c.inertia.y()*omega.y(),c.inertia.z()*omega.z());
            out.requested_torque+=tf::Vector3(c.inertia.x()*alpha.x(),c.inertia.y()*alpha.y(),c.inertia.z()*alpha.z())+omega.cross(iw);
        }
        if(stop||mode_==Mode::Brake) {
            out.force=bounded(out.requested_force,c.force*(angular_brake_latched_?0.80:0.95));
            out.torque=bounded(out.requested_torque,c.torque*std::max(0.0,1-out.force.length()/c.force));
        } else if(angular_brake_latched_) {
            out.torque=bounded(out.requested_torque,c.torque*0.80);
            out.force=bounded(out.requested_force,c.force*std::max(0.0,1-out.torque.length()/c.torque));
        } else {
            const double scale=std::max(1.0,out.requested_force.length()/c.force+out.requested_torque.length()/c.torque);
            out.force=out.requested_force/scale;out.torque=out.requested_torque/scale;
        }
        if(!stop&&!angular_brake_latched_) {
            const tf::Vector3 old_force=tf::quatRotate(q.inverse(),previous_force_world_),old_torque=tf::quatRotate(q.inverse(),previous_torque_world_);
            out.force=old_force+bounded(out.force-old_force,c.force_slew*dt);
            out.torque=old_torque+bounded(out.torque-old_torque,c.torque_slew*dt);
        }
        const double final_scale=std::max(1.0,out.force.length()/c.force+out.torque.length()/c.torque);
        out.force/=final_scale;out.torque/=final_scale;
        previous_force_world_=tf::quatRotate(q,out.force);previous_torque_world_=tf::quatRotate(q,out.torque);
        out.force_scale=out.requested_force.length()>1e-12?out.force.length()/out.requested_force.length():1;
        out.torque_scale=out.requested_torque.length()>1e-12?out.torque.length()/out.requested_torque.length():1;
        for(int i=0;i<3;++i) if(!std::isfinite(out.force[i])||!std::isfinite(out.torque[i])) throw std::runtime_error("Non-finite wrench");
        return out;
    }
};
}
