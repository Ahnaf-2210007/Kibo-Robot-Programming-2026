#pragma once
#include "robot_state.h"
namespace wrench_control {
struct CaptureOutput {
    tf::Vector3 force{0,0,0},velocity{0,0,0};
    bool capturing=false,stalled=false;
};
class TerminalCapture {
    tf::Vector3 integral_{0,0,0},previous_integral_{0,0,0};
    double best_=1e9,progress_=-1,stall_until_=-1,stall_cooldown_=-1;
    bool holding_=false,force_capture_=false,fallback_=false;
    tf::Vector3 last_error_{0,0,0};unsigned reversals_=0;
public:
    void reset(){integral_=previous_integral_=tf::Vector3(0,0,0);best_=1e9;progress_=stall_until_=stall_cooldown_=-1;holding_=force_capture_=fallback_=false;reversals_=0;last_error_=tf::Vector3(0,0,0);}
    void request(){force_capture_=true;holding_=false;}
    const tf::Vector3& integral()const{return integral_;}
    CaptureOutput control(const RobotState& s,const tf::Vector3& target,const Config& c,
                          double limit,bool geometry_ok,bool judge,double now,double dt,double shared_safe=-1){
        (void)geometry_ok; // Full geometry remains required by the judgement gate.
        Config active=c;
        if(last_error_.length()>.005&&(target-s.position).length()>.005&&last_error_.dot(target-s.position)<0){
            if(++reversals_>=3)fallback_=true;
        }
        last_error_=target-s.position;
        if(fallback_)active.fast_capture=false;
        CaptureOutput out;const auto error=target-s.position;const double d=error.length();
        limit=std::max(.005,limit);
        if(progress_<0||d<best_-.001){best_=d;progress_=now;}
        if(d>.95*limit||s.velocity_world.length()>.03)holding_=false;
        if(d<.75*limit&&s.velocity_world.length()<.02){holding_=true;force_capture_=false;}
        if(!holding_&&d>.75*limit&&s.velocity_world.length()<.006&&now-progress_>1.5&&now>=stall_cooldown_){
            stall_until_=now+2.5;stall_cooldown_=now+4.0;
        }
        out.stalled=now<stall_until_&&!holding_;
        out.capturing=!judge&&(!holding_||force_capture_);
        previous_integral_=integral_;
        // Bounded disturbance rejection. Freeze while judging or moving too fast;
        // the allocator can roll back this update if it cannot realize the force.
        if(!judge&&s.velocity_world.length()<.03)
            integral_=bounded(integral_+error*(c.mass*.04*dt),.025);
        if(out.capturing){
            // Stop inside the qualification region, with room for uncertainty and drift.
            const double interior=std::max(0.0,.55*limit-s.position_uncertainty-std::max(0.0,s.velocity_uncertainty)*c.delay);
            const double travel=std::max(0.0,d-interior);
            const double safe=shared_safe>=0?shared_safe:std::max(0.0,std::sqrt(c.braking*c.braking*c.delay*c.delay+2*c.braking*travel)-c.braking*c.delay);
            const bool fast=active.fast_capture&&d>.85*limit;
            const double gain=active.fast_capture?(out.stalled?c.capture_stall_gain:c.capture_gain):.5;
            const double cap=active.fast_capture?(out.stalled?c.capture_stall_speed:c.capture_speed):.025;
            const double speed=std::min(std::min(gain*d,safe),fast||out.stalled?cap:std::min(cap,.025));
            out.velocity=d>1e-8?error*(speed/d):tf::Vector3(0,0,0);
            out.force=bounded((out.velocity-s.velocity_world)*(c.mass*(active.fast_capture?c.capture_velocity_gain:.9))+integral_,active.fast_capture?(out.stalled?c.capture_stall_force:c.capture_force):(out.stalled?.065:.060));
        }else out.force=(error*c.hold_position_gain-s.velocity_world*c.hold_velocity_gain)*c.mass+integral_;
        return out;
    }
    void antiWindup(const tf::Vector3& requested,const tf::Vector3& applied,const tf::Vector3& error){
        if((requested-applied).dot(error)>1e-8)integral_=previous_integral_;
    }
};
}
