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
#include "terminal_capture.h"
#include "predictive_braking.h"
#include "motion_profiles.h"
#include "rotation_coordinator.h"
namespace wrench_control {
struct Output {
    tf::Vector3 force{0,0,0},torque{0,0,0},requested_force{0,0,0},requested_torque{0,0,0},reference{0,0,0};
    tf::Vector3 reference_position{0,0,0},reference_acceleration{0,0,0},reference_angular{0,0,0},feedforward{0,0,0},feedback{0,0,0};
    tf::Quaternion reference_attitude{0,0,0,1};
    Mode mode=Mode::Initialize;const char* reason="startup";
    double distance=0,stopping=0,closing=0,lateral=0,force_scale=1,torque_scale=1,force_budget=0,torque_budget=0;
    double remaining_time=0,tracking_error=0;bool linear_braking=false,angular_braking=false;
    bool capturing=false,capture_stalled=false;
    BrakingRequirement braking;bool braking_verified=true;double delivered_braking=0,path_lateral_error=0;
    double along_force=0,linear_power=0,signed_error=0,leg_duration=0;
    tf::Vector3 allocated_force{0,0,0},allocated_torque{0,0,0},capture_integral{0,0,0};
    const char* transit_phase="inactive";double tracking_velocity_error=0;
    const char* profile="conservative";double active_speed=.18,active_acceleration=.025,active_braking=.015,linear_arrival=0,angular_arrival=0;
    DynamicsModel dynamics;unsigned generation=0,transitions=0,replans=0;
};
class Controller {
    double planned_closing_=0, initial_distance_=0;
    bool tracking_transit_=false, cruise_active_=false;
    TerminalCapture capture_;bool geometry_valid_=true;
    double leg_start_=-1;tf::Vector3 leg_axis_{0,0,0};
    StateEstimator estimator_;DynamicsEstimator dynamics_;SynchronizedTrajectory trajectory_;StateMachine machine_;
    bool pending_=true,linear_latch_=false,angular_latch_=false,terminal_latch_=false;
    double blocked_since_=-1,last_attempt_=-1;
    DynamicsModel current_model_;
    double last_command_=-1;
    unsigned replans_=0;
    tf::Vector3 angular_world_{0,0,0},previous_force_world_{0,0,0},previous_torque_world_{0,0,0};
public:
    void setGeometryValid(bool valid){geometry_valid_=valid;}
    void requestCapture(){capture_.request();}
    const RobotState& state()const{return estimator_.state();}
    const tf::Vector3& velocity()const{return state().velocity_world;}
    const tf::Vector3& angularVelocity()const{return angular_world_;}
    const DynamicsModel& dynamics()const{return current_model_;}
    bool ready()const{return state().valid;}
    void newTarget(){tracking_transit_=false;capture_.reset();leg_start_=-1;blocked_since_=last_attempt_=-1;pending_=true;replans_=0;linear_latch_=angular_latch_=terminal_latch_=false;}
    bool observe(const tf::Vector3& p,const tf::Quaternion& q,double stamp,const Config& c,const tf::Vector3& nav_v,const tf::Vector3& nav_w,bool verified){
        bool ok=estimator_.update(p,q,stamp,c,nav_v,nav_w,verified);angular_world_=tf::quatRotate(state().attitude,state().angular_velocity_body);
        if(ok)dynamics_.update(state(),c);else pending_=true;return ok;
    }
    Output command(const tf::Vector3&,const tf::Quaternion&,const tf::Vector3& target,const tf::Quaternion& attitude,
                   const Config& configured,double now,bool goal,bool judge,bool recover,bool emergency,double scoring_radius,const flight_envelope::Envelope& envelope){

        Output out;auto s=state();s.navigation_age=std::max(0.0,now-s.timestamp);
        if(leg_start_<0)initial_distance_=(target-s.position).length();
        Config c=activeProfile(configured,s,initial_distance_,0);
        if(envelope.enabled&&!envelope.inside(s.position)){c.speed=std::min(c.speed,.18);}
        out.profile=profileName(c);out.active_speed=c.speed;out.active_acceleration=c.acceleration;out.active_braking=c.braking;
        double dt=last_command_<0?0.02:std::max(0.001,std::min(0.10,now-last_command_));last_command_=now;
        if(!s.valid){
            tracking_transit_=false;
            capture_.reset();
            pending_=true;previous_force_world_=previous_torque_world_=tf::Vector3(0,0,0);
            machine_.update(Mode::Recover,now,c.min_dwell,true,"estimator_warmup");
            out.mode=machine_.mode();out.reason=machine_.reason();out.transitions=machine_.transitions();
            return out;
        }
        auto direction=target-s.position;if(direction.length()<1e-8)direction=s.velocity_world;
        auto model=dynamics_.model(tf::quatRotate(s.attitude.inverse(),direction),c);out.dynamics=model;current_model_=model;

        // Retain the V11.1 feedback reference; the independent predictive guard
        // below enforces a minimum braking force when the envelope is exceeded.
        const auto displacement=target-s.position;
        const double distance=displacement.length();
        if(leg_start_<0){leg_start_=now;leg_axis_=distance>1e-8?displacement/distance:tf::Vector3(0,0,0);}
        out.signed_error=displacement.dot(leg_axis_);out.leg_duration=now-leg_start_;
        out.path_lateral_error=(displacement-leg_axis_*out.signed_error).length();
        const auto axis=distance>1e-8?displacement/distance:tf::Vector3(0,0,0);
        const double available=std::max(0.0,distance-c.stop_margin-s.position_uncertainty);
        const double a=std::max(0.008,model.safe_braking);
        const auto reference_envelope=brakingRequirement(s,target,previous_force_world_,c,model,true);
        double safe_speed=c.unified_braking?std::max(0.0,reference_envelope.safe_speed-s.velocity_uncertainty):
            std::max(0.0,std::sqrt(a*a*c.delay*c.delay+2*a*available)-a*c.delay);
        if(envelope.enabled&&distance>1e-8){
            auto inflated=envelope;inflated.clearance+=2*s.position_uncertainty;
            const double clearance=inflated.freeDistance(s.position,axis,distance);
            const auto wall=stoppingEnvelope(clearance,s.velocity_world.dot(axis),s.position_uncertainty,
                s.velocity_uncertainty,reference_envelope.delay,a,c.stop_margin,model.effective_mass,c.force);
            safe_speed=std::min(safe_speed,wall.reference_speed);
        }
        const double desired_speed=std::min(c.speed,safe_speed);
        const auto desired_velocity=axis*desired_speed;
        const auto velocity_error=desired_velocity-s.velocity_world;
        const auto acceleration=bounded(velocity_error/std::max(0.8,2*c.delay),model.acceleration);
        const auto angular_error=rotationVector(s.attitude.inverse()*attitude);
        const double angular_distance=angular_error.length();
        const double angular_cap=std::min(c.rate,std::min(0.65*angular_distance,std::sqrt(2*model.angular_braking*angular_distance)));
        auto desired_omega=angular_distance>1e-8?angular_error*(angular_cap/angular_distance):tf::Vector3(0,0,0);
        const auto times=arrival(distance,s.velocity_world.dot(axis),angular_distance,angular_distance>1e-8?s.angular_velocity_body.dot(angular_error/angular_distance):0,c);
        LinearReference linear;linear.position=target;linear.velocity=desired_velocity;linear.acceleration=acceleration;
        AngularReference angular;angular.attitude=attitude;angular.velocity_world=tf::quatRotate(s.attitude,desired_omega);
        auto safety=assess(s,target,attitude,c,model);
        out.distance=distance;out.stopping=safety.stopping;out.closing=safety.closing;out.lateral=safety.lateral;
        // An emergency override is reserved for measured overspeed or a
        // departure from the verified flight region. The envelope itself
        // accounts for ordinary approach braking.
        linear_latch_=s.velocity_world.length()>c.speed+0.025;
        angular_latch_=s.angular_velocity_body.length()>c.rate+0.04;
        if(terminal_latch_ && (distance>0.18||s.velocity_world.length()>0.08))terminal_latch_=false;
        const double approach_speed=s.velocity_world.length()+s.velocity_uncertainty;
        const double handover=std::max(.07,std::min(.09,.55*scoring_radius+s.position_uncertainty+
            approach_speed*reference_envelope.delay+approach_speed*approach_speed/(2*a)));
        if(distance<handover&&s.velocity_world.length()<.04)terminal_latch_=true;
        const bool terminal=terminal_latch_||judge;
        const bool angular_terminal=judge||angular_distance<0.25||(!c.rotation_coordination&&terminal);
        // Preserve the verified low-speed CAPTURE/HOLD/JUDGE law. The transit
        // guard remains active through approach until terminal capture is latched.
        out.braking=brakingRequirement(s,target,previous_force_world_,c,model,
            !terminal&&!recover&&!emergency);
        if(terminal){
            const double speed=s.velocity_world.length();
            out.stopping=speed*speed/(2*a)+speed*c.delay;
            linear.position=target;linear.velocity=tf::Vector3(0,0,0);linear.acceleration=tf::Vector3(0,0,0);
        }
        tf::Vector3 planned_force(0,0,0), lateral_force(0,0,0);
        if(!tracking_transit_)cruise_active_=false;
        if(c.transit_plan && !terminal && !recover && !emergency){
            const double closing=s.velocity_world.dot(axis);
            const double horizon=std::max(dt,c.delay);
            const double mass=model.effective_mass;
            const double maxRamp=std::min(c.acceleration,model.acceleration);
            // Ask for useful thrust first. Reserve only the torque actually
            // requested this tick, with priority for translation on a long leg.
            auto omega_error=desired_omega-s.angular_velocity_body;
            if(c.schedule_motion && !angular_terminal && times.linear>times.angular &&
               closing<desired_speed-.005){
                const double torqueRoom=c.torque*std::max(0.0,1-mass*maxRamp/c.force);
                omega_error=bounded(omega_error,torqueRoom/c.hold_rate_gain);
                desired_omega=s.angular_velocity_body+omega_error;
                angular.velocity_world=tf::quatRotate(s.attitude,desired_omega);
            }
            const auto torque_request=angular_terminal?
                (bounded(angular_error*c.hold_attitude_gain,.10)-s.angular_velocity_body)*c.hold_rate_gain:
                omega_error*c.hold_rate_gain;
            const double remaining=c.force*std::max(0.0,1-torque_request.length()/c.torque);
            const auto lateral_velocity=s.velocity_world-axis*closing;
            lateral_force=bounded(-lateral_velocity*(mass*c.velocity_gain),.4*c.force);
            const double along_room=std::sqrt(std::max(0.0,remaining*remaining-lateral_force.dot(lateral_force)));
            const double ramp=std::min(maxRamp,along_room/mass);
            // A fully occupied torque budget permits coasting or braking, never
            // a divide by zero in the triangular profile.
            auto plan=transitStep(closing,safe_speed,c.speed,std::max(1e-8,ramp),a,horizon,available);
            // Follow the slope of the existing stopping curve as the remaining
            // distance shrinks. The delay has already been charged in safe_speed.
            if(safe_speed<c.speed && closing>0){
                const double slope=a*closing/std::max(.001,reference_envelope.safe_speed+a*reference_envelope.delay);
                const double approach=(safe_speed-closing)/horizon-slope;
                plan.acceleration=std::max(-a,std::min(plan.acceleration,approach));
                plan.velocity=closing+plan.acceleration*horizon;
                if(plan.acceleration < -1e-6)plan.phase="planned_brake";
            }
            // Enter cruise near the cap. Leave immediately when stopping distance binds.
            const double speed_error=c.speed-closing;
            cruise_active_=safe_speed>=c.speed && !out.braking.active &&
                std::abs(speed_error)<(cruise_active_?.018:.007);
            if(cruise_active_){
                plan.acceleration=std::max(-a,std::min(ramp,c.velocity_gain*speed_error));
                plan.velocity=closing+plan.acceleration*horizon;
                plan.phase="cruise";
            }
            linear.acceleration=axis*plan.acceleration;
            out.transit_phase=plan.phase;
            if(!tracking_transit_)planned_closing_=closing;
            // Previous desired velocity is compared with the new measurement.
            // Bound the error memory and reset it whenever transit is interrupted.
            const double tracking=std::max(-.025,std::min(.025,planned_closing_-closing));
            double along=plan.acceleration+(cruise_active_?0:tracking*c.velocity_gain);
            if(closing>=safe_speed)along=std::min(along,plan.acceleration);
            along=std::max(-a,std::min(ramp,along));
            planned_force=axis*(mass*along);
            planned_closing_=cruise_active_?c.speed:std::min(desired_speed,closing+tracking+plan.acceleration*dt);
            linear.velocity=axis*planned_closing_;
            tracking_transit_=true;
            out.tracking_velocity_error=(linear.velocity-s.velocity_world).length();
        }
        if(terminal||recover||emergency||!c.transit_plan||out.braking.active)tracking_transit_=false;
        if(angular_terminal)angular.velocity_world=tf::Vector3(0,0,0);

        CaptureOutput capture_output;
        if(terminal&&!recover&&!emergency){
            auto capture_config=c;
            capture_config.stop_margin=std::max(.001,.40*scoring_radius-s.position_uncertainty);
            const auto terminal_envelope=brakingRequirement(s,target,previous_force_world_,capture_config,model,!judge);
            const double terminal_safe=std::max(0.0,terminal_envelope.safe_speed-s.velocity_uncertainty);
            capture_output=capture_.control(s,target,c,scoring_radius,geometry_valid_,judge,now,dt,terminal_safe);
            linear.velocity=capture_output.velocity;linear.acceleration=tf::Vector3(0,0,0);
            out.capturing=capture_output.capturing;out.capture_stalled=capture_output.stalled;
            if(c.fast_capture&&out.capturing&&!judge)out.braking=terminal_envelope;

        }
        if(judge){linear.velocity=tf::Vector3(0,0,0);linear.acceleration=tf::Vector3(0,0,0);angular.velocity_world=tf::Vector3(0,0,0);}
        Mode desired=Mode::Cruise;const char* reason="trajectory_cruise";
        if(emergency){desired=Mode::Emergency;reason="emergency";}
        else if(recover||!s.valid){desired=Mode::Recover;reason="feedback_recovery";}
        else if(judge){desired=Mode::Judge;reason="judgment_active";}
        else if(out.braking.active){desired=Mode::Brake;reason="mandatory_predictive_braking";}
        else if(linear_latch_||angular_latch_){desired=Mode::Brake;reason="stopping_envelope";}
        else if(out.capturing){desired=Mode::Capture;reason=out.capture_stalled?"position_stall_correction":"active_terminal_capture";}
        else if(out.distance<(goal?0.025:0.035)&&s.velocity_world.length()<0.018&&s.angular_velocity_body.length()<0.025&&rotationVector(s.attitude.inverse()*attitude).length()<0.10){desired=Mode::Hold;reason="terminal_state";}
        else if(terminal){desired=Mode::Approach;reason="dynamic_terminal_region";}
        else if(desired_speed<c.speed-0.001){desired=Mode::Brake;reason="velocity_envelope";}
        else if(c.transit_plan && cruise_active_){desired=Mode::Cruise;reason="regulated_cruise";}
        else if(acceleration.length()>1e-5||angular_cap>0.02){desired=Mode::Accelerate;reason="scheduled_acceleration";}
        if(machine_.mode()==Mode::Hold&&!out.capturing&&!judge&&!emergency&&!recover&&!linear_latch_&&!angular_latch_&&out.distance<0.065&&s.velocity_world.length()<0.035&&rotationVector(s.attitude.inverse()*attitude).length()<0.18){desired=Mode::Hold;reason="hold_hysteresis";}
        machine_.update(desired,now,c.min_dwell,emergency||recover||linear_latch_||angular_latch_||out.braking.active,reason);
        ForceRequest force;
        if(terminal){
            force.feedback=capture_output.force;
            force.world=force.feedback;
        }else if(c.transit_plan&&!recover&&!emergency){
            force.feedforward=linear.acceleration*model.effective_mass;
            // Correct lateral drift and add the bounded longitudinal tracking term.
            force.feedback=lateral_force;
            force.feedback+=planned_force-force.feedforward;
            force.world=bounded(force.feedforward+force.feedback,c.force);
        }else{
            // One velocity loop: do not add a second copy as acceleration feedforward.
            force.feedback=acceleration*model.effective_mass;force.world=force.feedback;
        }
        auto torque=angular_terminal?
            (bounded(angular_error*c.hold_attitude_gain,0.10)-s.angular_velocity_body)*c.hold_rate_gain:
            (desired_omega-s.angular_velocity_body)*c.hold_rate_gain;
        if(linear_latch_&&!recover&&!emergency){
            tf::Vector3 axis=out.distance>1e-9?(target-s.position)/out.distance:tf::Vector3(0,0,0);
            auto lateral=s.velocity_world-axis*safety.closing;
            double needed=std::max(model.safe_braking,std::max(0.0,safety.closing)*std::max(0.0,safety.closing)/(2*std::max(0.02,out.distance-c.stop_margin)));
            force.world=safety.closing>0?-axis*(c.mass*needed)-lateral*(c.mass*c.velocity_gain):-s.velocity_world*(c.mass*c.velocity_gain);
        }
        // Linear braking never unconditionally clears the angular reference.
        if(angular_latch_)torque=-s.angular_velocity_body*c.hold_rate_gain;
        if(recover||emergency||!s.valid){force.world=bounded(-s.velocity_world*(c.force/0.025),c.force);torque=-s.angular_velocity_body*c.hold_rate_gain;}
        out.requested_force=tf::quatRotate(s.attitude.inverse(),force.world);out.requested_torque=torque;
        double position_lag=distance,angle_lag=angular_distance;
        double wf=1+std::min(4.0,position_lag/0.04),wt=1+std::min(4.0,angle_lag/0.10);
        out.linear_arrival=times.linear;out.angular_arrival=times.angular;
        if(c.rotation_coordination&&!terminal&&!judge){wf=times.force_weight;wt=times.torque_weight;}
        if(terminal){wt+=6;wf=1+std::min(2.0,distance/0.04);}
        if(linear_latch_||recover||emergency)wf+=12;if(angular_latch_||recover||emergency)wt+=12;
        auto allocated=allocate(out.requested_force,out.requested_torque,wf,wt,c);
        const auto velocity_body=tf::quatRotate(s.attitude.inverse(),s.velocity_world);
        reserveBraking(allocated.force,allocated.torque,out.braking,velocity_body,c);
        out.allocated_force=allocated.force;out.allocated_torque=allocated.torque;
        out.force=allocated.force;out.torque=allocated.torque;
        if(!terminal&&!angular_terminal&&!linear_latch_&&!angular_latch_&&!recover&&!emergency){
            auto old_f=tf::quatRotate(s.attitude.inverse(),previous_force_world_),old_t=tf::quatRotate(s.attitude.inverse(),previous_torque_world_);
            out.force=old_f+bounded(out.force-old_f,0.30*dt);out.torque=old_t+bounded(out.torque-old_t,0.015*dt);
        }
        double scale=std::max(1.0,out.force.length()/c.force+out.torque.length()/c.torque);out.force/=scale;out.torque/=scale;
        // Last operation after slew and shared-budget scaling: restore the braking
        // reservation if either changed it. Mandatory stops may bypass software slew.
        reserveBraking(out.force,out.torque,out.braking,velocity_body,c);
        out.braking_verified=brakingSatisfied(out.force,out.torque,out.braking,c);
        out.delivered_braking=-out.force.dot(out.braking.axis_body);
        if(!out.braking_verified)throw std::runtime_error("Final braking reservation violated");
        previous_force_world_=tf::quatRotate(s.attitude,out.force);previous_torque_world_=tf::quatRotate(s.attitude,out.torque);
        if(terminal&&!recover&&!emergency)capture_.antiWindup(force.world,previous_force_world_,displacement);
        out.capture_integral=capture_.integral();out.along_force=previous_force_world_.dot(axis);out.linear_power=previous_force_world_.dot(s.velocity_world);
        out.force_budget=out.force.length()/c.force;out.torque_budget=out.torque.length()/c.torque;
        out.force_scale=out.requested_force.length()>1e-12?out.force.length()/out.requested_force.length():1;
        out.torque_scale=torque.length()>1e-12?out.torque.length()/torque.length():1;
        dynamics_.record(now,previous_force_world_,out.torque,s.valid&&!recover&&!emergency&&!judge);
        out.mode=machine_.mode();out.reason=machine_.reason();out.transitions=machine_.transitions();out.generation=trajectory_.generation;
        out.linear_braking=out.braking.active||desired_speed<c.speed-0.001||linear_latch_;out.angular_braking=angular_cap<c.rate-0.001||angular_latch_;
        out.reference=linear.velocity;out.reference_position=linear.position;out.reference_acceleration=linear.acceleration;
        out.reference_attitude=angular.attitude;out.reference_angular=tf::quatRotate(s.attitude.inverse(),angular.velocity_world);
        out.feedforward=force.feedforward;out.feedback=force.world-force.feedforward;out.remaining_time=distance/std::max(0.02,desired_speed);out.tracking_error=position_lag;
        if(pending_&&!recover&&!emergency){pending_=false;++trajectory_.generation;out.generation=trajectory_.generation;}
        if(recover||emergency){
            out.reference=out.reference_acceleration=out.reference_angular=out.feedforward=tf::Vector3(0,0,0);
            out.feedback=force.world;out.remaining_time=0;
        }
        out.replans=replans_;
        for(int i=0;i<3;++i)if(!std::isfinite(out.force[i])||!std::isfinite(out.torque[i]))throw std::runtime_error("Non-finite wrench output");
        return out;
    }
};
inline double stoppingDistance(double speed,const Config& c){return speed*speed/(2*c.braking)+speed*c.delay+c.stop_margin;}
}
