#pragma once
#include "state_estimator.h"
#include "dynamics_estimator.h"
#include "position_controller.h"
#include "attitude_controller.h"
#include "wrench_allocator.h"
#include "safety_supervisor.h"
#include "control_state_machine.h"
#include "terminal_controller.h"
#include "flight_envelope.h"
#include "telemetry.h"
namespace wrench_control {
struct Output {
    tf::Vector3 force{0,0,0},torque{0,0,0},requested_force{0,0,0},requested_torque{0,0,0},reference{0,0,0};
    tf::Vector3 reference_position{0,0,0},reference_acceleration{0,0,0},reference_angular{0,0,0},feedforward{0,0,0},feedback{0,0,0};
    tf::Quaternion reference_attitude{0,0,0,1};
    Mode mode=Mode::Initialize;const char* reason="startup";
    double distance=0,stopping=0,closing=0,lateral=0,force_scale=1,torque_scale=1,force_budget=0,torque_budget=0;
    double remaining_time=0,tracking_error=0;bool linear_braking=false,angular_braking=false;
    DynamicsModel dynamics;unsigned generation=0,transitions=0,replans=0;
};
class Controller {
    StateEstimator estimator_;DynamicsEstimator dynamics_;SynchronizedTrajectory trajectory_;StateMachine machine_;
    bool pending_=true,linear_latch_=false,angular_latch_=false;
    double blocked_since_=-1,last_attempt_=-1;
    DynamicsModel current_model_;
    double last_command_=-1,last_plan_=-1,tracking_bad_since_=-1,terminal_blend_=0;
    unsigned replans_=0;
    tf::Vector3 angular_world_{0,0,0},previous_force_world_{0,0,0},previous_torque_world_{0,0,0};
public:
    const RobotState& state()const{return estimator_.state();}
    const tf::Vector3& velocity()const{return state().velocity_world;}
    const tf::Vector3& angularVelocity()const{return angular_world_;}
    const DynamicsModel& dynamics()const{return current_model_;}
    bool ready()const{return state().valid;}
    void newTarget(){blocked_since_=last_attempt_=-1;pending_=true;replans_=0;tracking_bad_since_=-1;linear_latch_=angular_latch_=false;}
    bool observe(const tf::Vector3& p,const tf::Quaternion& q,double stamp,const Config& c,const tf::Vector3& nav_v,const tf::Vector3& nav_w,bool verified){
        bool ok=estimator_.update(p,q,stamp,c,nav_v,nav_w,verified);angular_world_=tf::quatRotate(state().attitude,state().angular_velocity_body);
        if(ok)dynamics_.update(state(),c);else pending_=true;return ok;
    }
    Output command(const tf::Vector3&,const tf::Quaternion&,const tf::Vector3& target,const tf::Quaternion& attitude,
                   const Config& c,double now,bool goal,bool judge,bool recover,bool emergency,double scoring_radius,const flight_envelope::Envelope& envelope){
        Output out;auto s=state();s.navigation_age=std::max(0.0,now-s.timestamp);
        double dt=last_command_<0?0.02:std::max(0.001,std::min(0.10,now-last_command_));last_command_=now;
        auto direction=target-s.position;if(direction.length()<1e-8)direction=s.velocity_world;
        auto model=dynamics_.model(tf::quatRotate(s.attitude.inverse(),direction),c);out.dynamics=model;current_model_=model;
        if(recover||emergency||!s.valid)pending_=true;
        bool plan_blocked=false;
        if(pending_&&s.valid&&!recover&&!emergency){
            if(last_attempt_<0||now-last_attempt_>=0.25){
                last_attempt_=now;
                try{
                    trajectory_.plan(s,target,attitude,now,c,model);
                    if(!trajectory_.clear(envelope,2*s.position_uncertainty))throw std::runtime_error("Trajectory clearance failed");
                    pending_=false;last_plan_=now;blocked_since_=-1;
                }catch(const std::runtime_error&){
                    if(blocked_since_<0)blocked_since_=now;
                    if(now-blocked_since_>5.0)throw std::runtime_error("Trajectory remains infeasible after bounded braking recovery");
                }
            }
            if(pending_){recover=true;plan_blocked=true;}
        }
        Reference ref;
        if(!pending_)ref=trajectory_.sample(now);
        else {ref.linear.position=target;ref.angular.attitude=attitude;}
        auto safety=assess(s,target,attitude,c,model);
        out.distance=(target-s.position).length();out.stopping=safety.stopping;out.closing=safety.closing;out.lateral=safety.lateral;
        if(safety.linear)linear_latch_=true;
        else if(s.velocity_world.length()<0.025||safety.stopping<0.65*out.distance)linear_latch_=false;
        if(safety.angular)angular_latch_=true;else if(s.angular_velocity_body.length()<0.04)angular_latch_=false;
        double radius=approachRadius(s,model,scoring_radius);
        bool terminal=(!pending_&&ref.linear.terminal&&ref.angular.terminal)||judge;
        // Keep the scheduled trajectory inside the dynamic approach region until
        // it finishes; no unconditional 30 cm / 0.06 m/s slowdown.
        if(terminal)terminalReference(ref,s,target,attitude,c,goal);
        if(judge){ref.linear.velocity=tf::Vector3(0,0,0);ref.linear.acceleration=tf::Vector3(0,0,0);}
        Mode desired=Mode::Cruise;const char* reason="trajectory_cruise";
        if(emergency){desired=Mode::Emergency;reason="emergency";}
        else if(recover||!s.valid){desired=Mode::Recover;reason=plan_blocked?"trajectory_braking_recovery":"feedback_recovery";}
        else if(judge){desired=Mode::Judge;reason="judgment_active";}
        else if(linear_latch_||angular_latch_){desired=Mode::Brake;reason="stopping_envelope";}
        else if(out.distance<(goal?0.025:0.035)&&s.velocity_world.length()<0.018&&s.angular_velocity_body.length()<0.025&&rotationVector(s.attitude.inverse()*attitude).length()<0.10){desired=Mode::Hold;reason="terminal_state";}
        else if(terminal||out.distance<radius){desired=Mode::Approach;reason="dynamic_terminal_region";}
        else if(ref.linear.braking||ref.angular.braking){desired=Mode::Brake;reason="scheduled_deceleration";}
        else if(ref.linear.acceleration.length()>1e-5||ref.angular.acceleration_world.length()>1e-5){desired=Mode::Accelerate;reason="scheduled_acceleration";}
        if(machine_.mode()==Mode::Hold&&!judge&&!emergency&&!recover&&!linear_latch_&&!angular_latch_&&out.distance<0.065&&s.velocity_world.length()<0.035&&rotationVector(s.attitude.inverse()*attitude).length()<0.18){desired=Mode::Hold;reason="hold_hysteresis";}
        machine_.update(desired,now,c.min_dwell,emergency||recover||linear_latch_||angular_latch_,reason);
        terminal_blend_+=((terminal?1.0:0.0)-terminal_blend_)*std::min(1.0,dt/0.30);
        auto position_config=c;position_config.mass=model.effective_mass;
        auto force=positionControl(s,ref.linear,position_config,terminal_blend_);
        auto torque=attitudeControl(s,ref.angular,c,model);
        if(linear_latch_&&!recover&&!emergency){
            tf::Vector3 axis=out.distance>1e-9?(target-s.position)/out.distance:tf::Vector3(0,0,0);
            auto lateral=s.velocity_world-axis*safety.closing;
            double needed=std::max(model.safe_braking,std::max(0.0,safety.closing)*std::max(0.0,safety.closing)/(2*std::max(0.02,out.distance-c.stop_margin)));
            force.world=safety.closing>0?-axis*(c.mass*needed)-lateral*(c.mass*c.velocity_gain):-s.velocity_world*(c.mass*c.velocity_gain);
        }
        // Linear braking never unconditionally clears the angular reference.
        if(angular_latch_)torque=-s.angular_velocity_body*c.rate_gain;
        if(recover||emergency||!s.valid){force.world=bounded(-s.velocity_world*(c.force/0.025),c.force);torque=-s.angular_velocity_body*c.rate_gain;}
        out.requested_force=tf::quatRotate(s.attitude.inverse(),force.world);out.requested_torque=torque;
        double position_lag=(ref.linear.position-s.position).length(),angle_lag=rotationVector(s.attitude.inverse()*ref.angular.attitude).length();
        double wf=1+std::min(4.0,position_lag/0.04),wt=1+std::min(4.0,angle_lag/0.10);
        if(linear_latch_||recover||emergency)wf+=12;if(angular_latch_||recover||emergency)wt+=12;
        auto allocated=allocate(out.requested_force,out.requested_torque,wf,wt,c);
        out.force=allocated.force;out.torque=allocated.torque;
        if(!linear_latch_&&!angular_latch_&&!recover&&!emergency){
            auto old_f=tf::quatRotate(s.attitude.inverse(),previous_force_world_),old_t=tf::quatRotate(s.attitude.inverse(),previous_torque_world_);
            out.force=old_f+bounded(out.force-old_f,0.30*dt);out.torque=old_t+bounded(out.torque-old_t,0.015*dt);
        }
        double scale=std::max(1.0,out.force.length()/c.force+out.torque.length()/c.torque);out.force/=scale;out.torque/=scale;
        previous_force_world_=tf::quatRotate(s.attitude,out.force);previous_torque_world_=tf::quatRotate(s.attitude,out.torque);
        out.force_budget=out.force.length()/c.force;out.torque_budget=out.torque.length()/c.torque;
        out.force_scale=out.requested_force.length()>1e-12?out.force.length()/out.requested_force.length():1;
        out.torque_scale=torque.length()>1e-12?out.torque.length()/torque.length():1;
        dynamics_.record(now,previous_force_world_,out.torque,s.valid&&!recover&&!emergency&&!judge);
        out.mode=machine_.mode();out.reason=machine_.reason();out.transitions=machine_.transitions();out.generation=trajectory_.generation;
        out.linear_braking=ref.linear.braking||linear_latch_;out.angular_braking=ref.angular.braking||angular_latch_;
        out.reference=ref.linear.velocity;out.reference_position=ref.linear.position;out.reference_acceleration=ref.linear.acceleration;
        out.reference_attitude=ref.angular.attitude;out.reference_angular=tf::quatRotate(s.attitude.inverse(),ref.angular.velocity_world);
        out.feedforward=force.feedforward;out.feedback=force.world-force.feedforward;out.remaining_time=ref.linear.remaining_time;out.tracking_error=position_lag;
        if(!pending_&&!judge&&!recover&&!emergency&&now-last_plan_>1.0&&(position_lag>0.15||angle_lag>0.35)){
            if(tracking_bad_since_<0)tracking_bad_since_=now;
            if(now-tracking_bad_since_>0.6&&replans_<2){pending_=true;++replans_;tracking_bad_since_=-1;}
        }else tracking_bad_since_=-1;
        out.replans=replans_;
        for(int i=0;i<3;++i)if(!std::isfinite(out.force[i])||!std::isfinite(out.torque[i]))throw std::runtime_error("Non-finite wrench output");
        return out;
    }
};
inline double stoppingDistance(double speed,const Config& c){return speed*speed/(2*c.braking)+speed*c.delay+c.stop_margin;}
}
