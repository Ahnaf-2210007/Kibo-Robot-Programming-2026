#pragma once
#include <tf/transform_datatypes.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace wrench_control {
inline tf::Vector3 bounded(tf::Vector3 v,double cap) { double n=v.length(); return n>cap&&n>0?v*(std::max(0.0,cap)/n):v; }
inline tf::Vector3 rotationVector(tf::Quaternion q) {
    q.normalize();if(q.w()<0)q=tf::Quaternion(-q.x(),-q.y(),-q.z(),-q.w());
    tf::Vector3 v(q.x(),q.y(),q.z());double n=v.length();return n<1e-9?v*2:v*(2*std::atan2(n,q.w())/n);
}
inline tf::Quaternion rotation(const tf::Vector3& v) { double n=v.length();return n<1e-9?tf::Quaternion(0,0,0,1):tf::Quaternion(v/n,n); }
inline double motionTime(double d,double v,double a) { return d<=v*v/a?2*std::sqrt(d/a):d/v+v/a; }
struct Config {
    double mass=3.216,force=0.12,torque=0.006,speed=0.18,rate=0.35;
    double acceleration=0.025,braking=0.015,angular_acceleration=0.08,angular_braking=0.08;
    double position_gain=0.65,velocity_gain=1.6,attitude_gain=1.2,rate_gain=0.04;
    double hold_position_gain=0.10,hold_velocity_gain=0.65,hold_attitude_gain=0.40,hold_rate_gain=0.024;
    double delay=0.30,stop_margin=0.04,approach_speed=0.06,approach_radius=0.30;
    double min_dwell=0.45,estimator_window=0.12,estimator_filter=0.08;
    double capture_gain=.70,capture_stall_gain=1.0,capture_speed=.030,capture_stall_speed=.040;
    double capture_velocity_gain=1.0,capture_force=.065,capture_stall_force=.075;
    bool transit_plan=true,schedule_motion=true;
    bool fast_capture=true,unified_braking=true,rotation_coordination=true;
    bool simulator_fast=false;
    bool profile_verified=false,boundary_verified=false;
    bool navigation_verified=false,inertia_verified=false,adaptive_braking=false;
    tf::Vector3 inertia{0,0,0};
    void validate()const {
        for(double x:{mass,force,torque,speed,rate,acceleration,braking,angular_acceleration,angular_braking,position_gain,velocity_gain,attitude_gain,rate_gain,hold_position_gain,hold_velocity_gain,hold_attitude_gain,hold_rate_gain,delay,stop_margin,approach_speed,approach_radius,min_dwell,estimator_window,estimator_filter,capture_gain,capture_stall_gain,capture_speed,capture_stall_speed,capture_velocity_gain,capture_force,capture_stall_force})
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid controller parameter");
        if(force>0.12||torque>0.006||speed>((simulator_fast||(profile_verified&&boundary_verified))?.22:.18)||rate>0.35||mass*acceleration>force||mass*braking>force||estimator_window>0.30)
            throw std::runtime_error("Configuration exceeds baseline caps or model consistency");
        if(capture_force>force||capture_stall_force>force||capture_speed>.04||capture_stall_speed>.05)throw std::runtime_error("Invalid capture cap");
        if(inertia_verified)for(int i=0;i<3;++i)if(!std::isfinite(inertia[i])||inertia[i]<=0)throw std::runtime_error("Invalid verified inertia");
    }
};
struct RobotState {
    tf::Vector3 position{0,0,0},velocity_world{0,0,0},angular_velocity_body{0,0,0};
    tf::Vector3 acceleration_world{0,0,0},angular_acceleration_body{0,0,0};
    tf::Quaternion attitude{0,0,0,1};
    double timestamp=0,navigation_age=0,confidence=0,position_uncertainty=0.005,velocity_uncertainty=0.015;
    bool valid=false,fused=false;
};
struct DynamicsModel {
    double effective_mass=3.216,acceleration=0.025,braking_acceleration=0.015;
    double angular_acceleration=0.08,angular_braking=0.08;
    double force_response_delay=0.30,torque_response_delay=0.30,confidence=0,braking_sigma=0;
    double safe_braking=0.015,angular_feedforward_gain=0;
    unsigned acceleration_samples=0,braking_samples=0,angular_samples=0;
};
}
