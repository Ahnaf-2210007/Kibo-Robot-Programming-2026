#include <ros/ros.h>
#include <cstdio>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <tf/transform_datatypes.h>
#include "../include/wrench_control.h"
#include "../include/mission_budget.h"
#include "../include/calibrated_dynamics.h"
#include "../include/checkpoint_qualification.h"
#include "../include/flight_envelope.h"
#include <regex>
#include <iomanip>
#include <limits>
#include <ib2_msgs/Navigation.h>
#include "../include/pose_route.h"
#include "../include/pose_candidates.h"
#include "../include/route_time_model.h"
#include "../include/judge_geometry.h"
#include <krpc_ib2_msgs/CheckPoints.h>
#include <krpc_ib2_msgs/MissionFinished.h>
#include <krpc_ib2_msgs/MissionStart.h>
#include <krpc_ib2_msgs/CheckpointPassedAction.h>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <future>
#include <thread>
#include <set>
#include <map>
#include <chrono>
#include <sstream>
#include <stdexcept>
#include <vector>

struct CheckpointTarget {
    int checkpoint_id;
    geometry_msgs::PoseStamped pose;
    judge_geometry::Vector marker;
    double radius, centering_limit, roll_limit;
    bool is_goal = false;
};

class UserTemplate {
public:
    explicit UserTemplate(ros::NodeHandle& nh) : nh_(nh),
        checkpoint_("/event/checkpoint_passed", true) {
        ROS_INFO("V17_INIT_01 NODE_STARTED build=v17_fast_20261222");
        start_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
        finish_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
        checkpoints_service_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
        nh_.param("server_timeout", server_timeout_, 60.0);
        nh_.param("service_timeout", service_timeout_, 15.0);
        nh_.param("move_timeout", move_timeout_, 75.0);
        nh_.param("judge_timeout", judge_timeout_, 8.0);
        nh_.param("mission_time_limit", mission_limit_, 300.0);
        nh_.param("finish_margin", finish_margin_, 2.0);
        nh_.param("linear_speed_estimate", linear_speed_, 0.10);
        nh_.param("angular_speed_estimate", angular_speed_, 0.15);
        nh_.param("edge_overhead", edge_overhead_, 1.0);
        nh_.param("normal_target_time", target_time_, 150.0);
        nh_.param("hard_target_time", hard_target_time_, 185.0);
        nh_.param("startup_timeout_wall", startup_timeout_wall_, 120.0);
        nh_.param("mission_timeout_wall", mission_timeout_wall_, 1800.0);
        nh_.param("clock_stall_timeout_wall", clock_stall_timeout_wall_, 30.0);
        nh_.param("navigation_timeout_wall", navigation_timeout_wall_, 10.0);
        configureWrench();
        nh_.param("position_tolerance", position_tolerance_, 0.04);
        nh_.param("angle_tolerance", angle_tolerance_, 0.12);
        nh_.param("linear_velocity_tolerance", linear_tolerance_, 0.02);
        nh_.param("angular_velocity_tolerance", angular_tolerance_, 0.03);
        nh_.param("stable_duration", stable_duration_, 0.4);
        nh_.param("settle_timeout", settle_timeout_, 6.0);
        nh_.param("goal_position_tolerance", goal_position_tolerance_, 0.03);
        nh_.param("goal_stable_duration", goal_stable_duration_, 1.2);
        nh_.param("level3_margin_factor", band_margin_, 0.7);
        if (!std::isfinite(band_margin_) || band_margin_ <= 0 || band_margin_ >= 1 ||
            !std::isfinite(goal_position_tolerance_) || goal_position_tolerance_ <= 0 ||
            !std::isfinite(goal_stable_duration_) || goal_stable_duration_ <= 0 || goal_stable_duration_ > settle_timeout_)
            throw std::runtime_error("Invalid goal or scoring margin parameter");
        for (double value : {mission_limit_, finish_margin_, linear_speed_, angular_speed_, edge_overhead_,
                            position_tolerance_, angle_tolerance_, linear_tolerance_, angular_tolerance_,
                            stable_duration_, settle_timeout_})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Parameters must be finite and positive");
        if (finish_margin_ >= mission_limit_ || stable_duration_ > settle_timeout_)
            throw std::runtime_error("Invalid deadline or settling configuration");
        navigation_sub_ = nh_.subscribe("/sensor_fusion/navigation", 1, &UserTemplate::navigationCallback, this);
        for (double value : {server_timeout_, service_timeout_, move_timeout_, judge_timeout_,startup_timeout_wall_,mission_timeout_wall_,clock_stall_timeout_wall_,navigation_timeout_wall_})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Timeout parameters must be finite and positive");
        start_sub_ = nh_.subscribe("/ib2_user/start", 1, &UserTemplate::startCallback, this);
        stop_service_ = nh_.advertiseService("/ib2_user/stop", &UserTemplate::stopProcessing, this);
        ROS_INFO("V17_INIT_02 CONFIG_VALID");
        ros::param::set("/ib2_user/ready", true);
        ROS_INFO("C++ V17 ready: direct body wrench, target %.1fs, deadline %.1fs", target_time_, mission_limit_);
    }

    void run() {
        ros::AsyncSpinner spinner(3);
        control_thread_ = std::thread(&UserTemplate::controlLoop, this);
        spinner.start();
        const auto waiting_since=ros::WallTime::now();
        double last_heartbeat=-1;
        while(ros::ok()&&!mission_done_&&!stopped_){
            const double wall=ros::WallTime::now().toSec();
            const double began=mission_wall_started_.load();
            if((began>0&&wall-began>mission_timeout_wall_)||
               (!started_&&(ros::WallTime::now()-waiting_since).toSec()>startup_timeout_wall_)){
                ROS_ERROR("V17_WATCHDOG wall-time limit reached; ending run with incomplete status");
                stopped_=true;break;
            }
            if(wall-last_heartbeat>=10){
                ROS_INFO("V17_HEARTBEAT started=%d done=%d wall_elapsed=%.1f simulation_elapsed=%.1f navigation_ready=%d",
                    static_cast<int>(started_.load()),static_cast<int>(mission_done_.load()),began>0?wall-began:0,
                    mission_started_.load()>0?ros::Time::now().toSec()-mission_started_.load():0,static_cast<int>(navigation_ready_.load()));
                last_heartbeat=wall;
            }
            ros::WallDuration(0.05).sleep();
        }
        // Finish re-evaluates the goal over a hold window. Keep feedback active.
        if(goal_hold_ready_&&!stopped_&&ros::ok()){finishing_goal_=true;notifyMissionEnded();finishing_goal_=false;}
        stopped_=true;
        cancelActions();
        const auto brake_until=ros::WallTime::now()+ros::WallDuration(12.1);
        while(ros::ok()&&!emergency_done_&&ros::WallTime::now()<brake_until)ros::WallDuration(0.02).sleep();
        disableWrench();
        if(started_&&ros::ok())notifyMissionEnded();
        control_exit_=true;
        if(control_thread_.joinable())control_thread_.join();
        ros::param::set("/ib2_user/ready",false);
        ros::shutdown();
        spinner.stop();
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber start_sub_;
    ros::ServiceServer stop_service_;
    actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_;
    ros::ServiceClient start_service_, finish_service_, checkpoints_service_;
    std::atomic<bool> started_{false}, stopped_{false}, finishing_goal_{false};
    std::atomic<bool> goal_hold_ready_{false};
    std::atomic<bool> mission_done_{false}, mission_complete_{false}, finish_attempted_{false};
    std::atomic<double> mission_wall_started_{0.0};
    double startup_timeout_wall_=120,mission_timeout_wall_=1800,clock_stall_timeout_wall_=30,navigation_timeout_wall_=10;
    std::mutex action_mutex_;
    bool judging_ = false;
    double server_timeout_, service_timeout_, move_timeout_, judge_timeout_;
    double mission_limit_, finish_margin_, linear_speed_, angular_speed_, edge_overhead_;
    double position_tolerance_, angle_tolerance_, linear_tolerance_, angular_tolerance_;
    double stable_duration_, settle_timeout_;
    double goal_position_tolerance_, goal_stable_duration_, band_margin_;
    std::atomic<double> mission_deadline_{0.0};
    double target_time_ = 150.0, hard_target_time_=185.0;
    std::string nav_linear_frame_,nav_angular_frame_;
    std::atomic<bool> leg_degraded_{false};
    bool first_trajectory_=false,route_announced_=false;
    std::atomic<double> mission_started_{0.0};
    wrench_control::RouteTimeModel route_time_;
    double pending_reserve_=0.0, pending_expected_=0.0, leg_deadline_=0.0;
    double motion_deadline_=0,capture_deadline_=0,judge_expected_=1.5,judge_latency_=1.0;
    bool leg_started_=false;
    bool enable_pose_offsets_=false, all_level3_=true;
    std::map<int,int> awarded_bands_;
    flight_envelope::Envelope envelope_;
    std::string boundary_frame_;
    std::atomic<bool> navigation_ready_{false}, forced_recovery_{false};
    bool emergency_=false, judgment_hold_=false, control_has_target_=false;
    std::atomic<bool> emergency_done_{true};
    double emergency_sim_end_=0, emergency_wall_end_=0;
    CheckpointTarget control_target_;
    double navigation_sim_received_ = 0.0;
    wrench_control::Config control_config_;
    double expected_capture_=3.17; // V14: 25.359 capture-active seconds / eight awards.
    bool compact_calibration_=false;
    double last_calibration_=-1;
    wrench_control::Controller controller_;
    ros::Publisher wrench_pub_;
    std::thread control_thread_;
    std::atomic<bool> control_exit_{false};
    std::mutex control_mutex_;
    bool wrench_active_ = false;
    tf::Vector3 target_position_;
    tf::Quaternion target_attitude_;

    static tf::Vector3 point(const geometry_msgs::Pose& pose) {
        return tf::Vector3(pose.position.x,pose.position.y,pose.position.z);
    }

    void configureWrench() {
        bool builtin=true;
        ros::param::get("/platform_launch/ctl_only",builtin);
        if (builtin) throw std::runtime_error("V17 requires platform_launch/ctl_only=false");
        bool calibration_stream=false;nh_.param("enable_calibration_stream",calibration_stream,false);
        compact_calibration_=calibration_stream;
        nh_.param("wrench_mass",control_config_.mass,3.216);
        nh_.param("wrench_max_force",control_config_.force,0.12);
        nh_.param("wrench_max_torque",control_config_.torque,0.006);
        nh_.param("wrench_max_speed",control_config_.speed,0.18);
        nh_.param("wrench_max_rate",control_config_.rate,0.35);
        nh_.param("wrench_braking_acceleration",control_config_.braking,0.015);
        nh_.param("wrench_angular_braking",control_config_.angular_braking,0.08);
        nh_.param("wrench_position_gain",control_config_.position_gain,0.65);
        nh_.param("wrench_velocity_gain",control_config_.velocity_gain,1.6);
        nh_.param("wrench_attitude_gain",control_config_.attitude_gain,1.2);
        nh_.param("wrench_rate_gain",control_config_.rate_gain,0.04);
        nh_.param("wrench_hold_position_gain",control_config_.hold_position_gain,0.10);
        nh_.param("wrench_hold_velocity_gain",control_config_.hold_velocity_gain,0.65);
        nh_.param("wrench_hold_attitude_gain",control_config_.hold_attitude_gain,0.40);
        nh_.param("wrench_hold_rate_gain",control_config_.hold_rate_gain,0.024);
        nh_.param("wrench_braking_delay",control_config_.delay,0.30);
        nh_.param("wrench_stopping_margin",control_config_.stop_margin,0.04);
        nh_.param("wrench_approach_speed",control_config_.approach_speed,0.06);
        nh_.param("wrench_approach_radius",control_config_.approach_radius,0.30);
        nh_.param("wrench_acceleration",control_config_.acceleration,0.025);
        nh_.param("wrench_angular_acceleration",control_config_.angular_acceleration,0.08);
        nh_.param("state_min_dwell",control_config_.min_dwell,0.45);
        nh_.param("estimator_window",control_config_.estimator_window,0.18);
        nh_.param("estimator_filter",control_config_.estimator_filter,0.10);
        nh_.param("navigation_twist_verified",control_config_.navigation_verified,false);
        nh_.param("adaptive_braking",control_config_.adaptive_braking,false);
        nh_.param("inertia_verified",control_config_.inertia_verified,false);
        if(control_config_.navigation_verified){
            bool timestamps=false;nh_.param("navigation_twist_cotimed",timestamps,false);
            nh_.param<std::string>("navigation_linear_frame",nav_linear_frame_,"");
            nh_.param<std::string>("navigation_angular_frame",nav_angular_frame_,"");
            if(!timestamps||(nav_linear_frame_!="world"&&nav_linear_frame_!="body")||(nav_angular_frame_!="world"&&nav_angular_frame_!="body"))
                throw std::runtime_error("Twist fusion requires verified co-timing and explicit world/body frames");
        }
        if(control_config_.inertia_verified){std::vector<double> values;
            if(!nh_.getParam("inertia_diagonal",values)||values.size()!=3)throw std::runtime_error("Verified diagonal inertia required");
            control_config_.inertia=tf::Vector3(values[0],values[1],values[2]);
        }
        nh_.param("enable_pose_offsets",enable_pose_offsets_,true);
        nh_.param("boundary_verified",envelope_.enabled,false);
        nh_.param("boundary_clearance",envelope_.clearance,0.12);
        nh_.param("route_expected_capture_seconds",expected_capture_,3.17);
        if(!std::isfinite(expected_capture_) || expected_capture_<0 || expected_capture_>8)throw std::runtime_error("Invalid expected capture time");
        nh_.param("enable_transit_plan",control_config_.transit_plan,true);
        nh_.param("enable_scheduled_references",control_config_.schedule_motion,true);
        nh_.param("enable_fast_capture",control_config_.fast_capture,true);
        nh_.param("enable_unified_braking",control_config_.unified_braking,true);
        nh_.param("enable_rotation_coordination",control_config_.rotation_coordination,true);
        nh_.param("capture_distance_gain",control_config_.capture_gain,.70);
        nh_.param("capture_stall_gain",control_config_.capture_stall_gain,1.0);
        nh_.param("capture_max_speed",control_config_.capture_speed,.030);
        nh_.param("capture_stall_speed",control_config_.capture_stall_speed,.040);
        nh_.param("capture_velocity_gain",control_config_.capture_velocity_gain,1.0);
        nh_.param("capture_max_force",control_config_.capture_force,.065);
        nh_.param("capture_stall_force",control_config_.capture_stall_force,.075);
        wrench_control::Calibration cal;
        nh_.param("calibration/schema_version",cal.schema,0);
        nh_.param("calibration/verified",cal.verified,false);
        nh_.param("calibration/command_limits_verified",cal.limits_verified,false);
        nh_.param("calibration/combined_wrench_verified",cal.wrench_verified,false);
        nh_.param("calibration/sample_count",cal.samples,0);
        nh_.param("calibration/validation_sample_count",cal.validation_samples,0);
        nh_.param("calibration/effective_mass",cal.mass,0.0);
        nh_.param("calibration/mass_uncertainty",cal.mass_uncertainty,0.0);
        nh_.param("calibration/acceleration_supported",cal.acceleration,0.0);
        nh_.param("calibration/braking_lower_bound",cal.braking,0.0);
        nh_.param("calibration/speed_supported",cal.speed,0.0);
        nh_.param("calibration/response_delay_upper_bound",cal.delay,0.0);
        nh_.param("calibration/validation_error",cal.error,1.0);
        nh_.param<std::string>("calibration/source_run",cal.source,"");
        nh_.param<std::string>("calibration/validation_run",cal.validation,"");
        nh_.getParam("calibration/directional_braking_bounds",cal.directional_braking);
        nh_.getParam("calibration/directional_sample_counts",cal.directional_samples);
        std::string profile;nh_.param<std::string>("maximum_requested_profile",profile,"balanced");
        if(profile!="conservative"&&profile!="balanced"&&profile!="fast"&&profile!="simulator_fast")throw std::runtime_error("Invalid profile");
        control_config_.profile_verified=cal.valid()&&envelope_.enabled;
        control_config_.boundary_verified=envelope_.enabled;
        bool simulation_clock=false;
        nh_.param("/use_sim_time",simulation_clock,false);
        control_config_.simulator_fast=profile=="simulator_fast"&&simulation_clock;
        if(control_config_.simulator_fast){
            control_config_.speed=.22;
            control_config_.acceleration=.030;
            control_config_.braking=.025;
            ROS_WARN("V17 experimental simulator profile: speed=0.22 acceleration=0.030 braking=0.025");
        }else if(control_config_.profile_verified&&(profile=="balanced"||profile=="fast")){
            control_config_.mass=cal.mass+cal.mass_uncertainty;
            control_config_.speed=std::min(profile=="fast"?.22:.20,cal.speed);
            control_config_.acceleration=std::min(profile=="fast"?.030:.028,cal.acceleration);
            control_config_.braking=std::min(profile=="fast"?.025:.020,cal.braking);
            control_config_.delay=cal.delay;
        }else ROS_WARN("V17 conservative profile: calibration or physical map not validated");
        control_config_.validate();
        // Retain the established command caps; planning never raises them.
        if (control_config_.force>0.12 || control_config_.torque>0.006 || control_config_.speed>((control_config_.simulator_fast||control_config_.profile_verified)?.22:.18) || control_config_.rate>0.35)
            throw std::runtime_error("V17 caps must not exceed the V7 baseline");
        if (!std::isfinite(target_time_) || target_time_<=0 || target_time_>mission_limit_ ||
            !std::isfinite(hard_target_time_) || hard_target_time_<=0 || hard_target_time_>mission_limit_ || mission_limit_>300)
            throw std::runtime_error("Invalid target time");
        if (envelope_.enabled) {
            std::vector<double> lo,hi,boxes;
            if (!nh_.getParam("boundary_min",lo) || !nh_.getParam("boundary_max",hi) || lo.size()!=3 || hi.size()!=3 ||
                !nh_.getParam("boundary_frame",boundary_frame_) || boundary_frame_.empty())
                throw std::runtime_error("Verified boundaries require min/max and navigation frame");
            if (!std::isfinite(envelope_.clearance) || envelope_.clearance<=0)
                throw std::runtime_error("Invalid boundary clearance");
            envelope_.room={tf::Vector3(lo[0],lo[1],lo[2]),tf::Vector3(hi[0],hi[1],hi[2])};
            flight_envelope::Envelope::validate(envelope_.room);
            for (int i=0;i<3;++i) if (hi[i]-lo[i]<=2*envelope_.clearance)
                throw std::runtime_error("Boundary clearance leaves no flight room");
            nh_.getParam("keepout_boxes",boxes);
            if (boxes.size()%6) throw std::runtime_error("Keep-out boxes require six coordinates each");
            for (size_t i=0;i<boxes.size();i+=6) {
                flight_envelope::Box box{tf::Vector3(boxes[i],boxes[i+1],boxes[i+2]),tf::Vector3(boxes[i+3],boxes[i+4],boxes[i+5])};
                flight_envelope::Envelope::validate(box);
                envelope_.obstacles.push_back(box);
            }
        } else ROS_WARN("V17 boundary map not supplied: physical boundary/obstacle protection is inactive");
        wrench_pub_=nh_.advertise<geometry_msgs::WrenchStamped>("/ctl/wrench",1,false);
    }

    void zeroWrench() {
        geometry_msgs::WrenchStamped msg;
        msg.header.stamp=ros::Time::now(); msg.header.frame_id="body";
        wrench_pub_.publish(msg);
    }
    void disableWrench() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        wrench_active_=false; emergency_=false; emergency_done_=true;
        zeroWrench();
    }
    void beginEmergencyUnlocked() {
        if (emergency_) return;
        emergency_=true; emergency_done_=false;
        const double now=ros::Time::now().toSec();
        const double hard=mission_started_.load()>0 ? mission_started_.load()+mission_limit_ : now+3;
        const double braking_time=std::min(8.0,std::max(2.0,std::max(controller_.velocity().length()/control_config_.braking,controller_.angularVelocity().length()/control_config_.angular_braking)+control_config_.delay));
        emergency_sim_end_=std::min(now+braking_time,hard);
        emergency_wall_end_=ros::WallTime::now().toSec()+12.0;
        ROS_WARN("V17 controlled stop requested; braking only while fresh feedback is available");
    }
    void requestEmergency() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (wrench_active_) beginEmergencyUnlocked();
        else { emergency_done_=true; zeroWrench(); }
    }
    void setWrenchTarget(const geometry_msgs::Pose& pose, const CheckpointTarget* cp=nullptr) {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (!running()) return;
        if (!envelope_.inside(point(pose))) throw std::runtime_error("Target outside verified free flight region");
        target_position_=point(pose);
        tf::quaternionMsgToTF(pose.orientation,target_attitude_); target_attitude_.normalize();
        controller_.newTarget();
        control_has_target_=cp!=nullptr;
        if (cp) control_target_=*cp;
        judgment_hold_=false;
        wrench_active_=true;
    }
    void setJudgmentHold(bool value) {
        std::lock_guard<std::mutex> lock(control_mutex_);
        judgment_hold_=value;
    }
    bool brakeAndWait(double seconds) {
        forced_recovery_=true;
        const double until=ros::Time::now().toSec()+seconds;
        while (running() && ros::Time::now().toSec()<until) {
            bool rest=false;
            {
                std::lock_guard<std::mutex> lock(control_mutex_);
                rest=navigation_ready_ && controller_.velocity().length()<0.025 && controller_.angularVelocity().length()<0.05;
            }
            if (rest) { forced_recovery_=false; return true; }
            if (!pause(0.02)) break;
        }
        forced_recovery_=false;
        return false;
    }
    static std::string jsonVector(const tf::Vector3& v) {
        std::ostringstream out;
        out<<std::fixed<<std::setprecision(6)<<"["<<v.x()<<","<<v.y()<<","<<v.z()<<"]";
        return out.str();
    }
    void logControl(const ib2_msgs::Navigation& sample,const tf::Quaternion& q,
                    const wrench_control::Output& out,double age,bool boundary_brake) {
        std::ostringstream log;
        log<<std::fixed<<std::setprecision(6);
        log<<"V17_TELEMETRY {\"simulation_time\":"<<ros::Time::now().toSec()
           <<",\"checkpoint_id\":"<<(control_has_target_?control_target_.checkpoint_id:-1)
           <<",\"control_mode\":\""<<wrench_control::modeName(out.mode)<<"\""
           <<",\"motion_profile\":\""<<out.profile<<"\""
           <<",\"transit_phase\":\""<<out.transit_phase<<"\",\"tracking_velocity_error\":"<<out.tracking_velocity_error
           <<",\"active_speed_limit\":"<<out.active_speed<<",\"active_acceleration\":"<<out.active_acceleration
           <<",\"active_braking\":"<<out.active_braking
           <<",\"physical_deceleration\":"<<(controller_.state().acceleration_world.dot(controller_.velocity())<0)
           <<",\"linear_arrival_estimate\":"<<out.linear_arrival<<",\"angular_arrival_estimate\":"<<out.angular_arrival
           <<",\"target_xyz\":"<<jsonVector(target_position_)
           <<",\"signed_along_path_error\":"<<out.signed_error
           <<",\"force_along_target\":"<<out.along_force
           <<",\"linear_power\":"<<out.linear_power
           <<",\"capture_active\":"<<out.capturing
           <<",\"capture_stalled\":"<<out.capture_stalled
           <<",\"capture_integral_world\":"<<jsonVector(out.capture_integral)
           <<",\"leg_duration\":"<<out.leg_duration
           <<",\"navigation_stamp\":"<<controller_.state().timestamp
           <<",\"estimated_acceleration_world\":"<<jsonVector(controller_.state().acceleration_world)
           <<",\"model_acceleration_world\":"<<jsonVector(tf::quatRotate(q,out.force)/out.dynamics.effective_mass)
           <<",\"allocated_force_body\":"<<jsonVector(out.allocated_force)
           <<",\"allocated_torque_body\":"<<jsonVector(out.allocated_torque)
           <<",\"position_xyz\":"<<jsonVector(point(sample.pose.pose))
           <<",\"navigation_velocity_raw\":"<<jsonVector(tf::Vector3(sample.twist.linear.x,sample.twist.linear.y,sample.twist.linear.z))
           <<",\"estimated_velocity_world\":"<<jsonVector(controller_.velocity())
           <<",\"reference_velocity_world\":"<<jsonVector(out.reference)
           <<",\"orientation_xyzw\":["<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"]"
           <<",\"angular_velocity_world\":"<<jsonVector(controller_.angularVelocity())
           <<",\"requested_force_body\":"<<jsonVector(out.requested_force)
           <<",\"commanded_force_body\":"<<jsonVector(out.force)
           <<",\"requested_torque_body\":"<<jsonVector(out.requested_torque)
           <<",\"commanded_torque_body\":"<<jsonVector(out.torque)
           <<",\"force_scale\":"<<out.force_scale<<",\"torque_scale\":"<<out.torque_scale
           <<",\"stopping_distance\":"<<out.stopping<<",\"remaining_distance\":"<<out.distance
           <<",\"closing_speed\":"<<out.closing<<",\"lateral_speed\":"<<out.lateral
           <<",\"reference_position\":"<<jsonVector(out.reference_position)
           <<",\"reference_acceleration\":"<<jsonVector(out.reference_acceleration)
           <<",\"reference_attitude\":"<<wrench_control::jsonQuaternion(out.reference_attitude)
           <<",\"reference_angular_body\":"<<jsonVector(out.reference_angular)
           <<",\"force_feedforward_world\":"<<jsonVector(out.feedforward)
           <<",\"force_feedback_world\":"<<jsonVector(out.feedback)
           <<",\"force_budget\":"<<out.force_budget<<",\"torque_budget\":"<<out.torque_budget
           <<",\"braking_required\":"<<out.braking.active<<",\"braking_feasible\":"<<out.braking.feasible
           <<",\"braking_verified\":"<<out.braking_verified<<",\"braking_required_force\":"<<out.braking.required_force
           <<",\"braking_reserved_force\":"<<out.braking.reserved_force<<",\"braking_delivered_force\":"<<out.delivered_braking
           <<",\"braking_safe_speed\":"<<out.braking.safe_speed<<",\"braking_effective_delay\":"<<out.braking.delay
           <<",\"path_lateral_error\":"<<out.path_lateral_error
           <<",\"linear_braking\":"<<out.linear_braking<<",\"angular_braking\":"<<out.angular_braking
           <<",\"trajectory_remaining\":"<<out.remaining_time<<",\"tracking_error\":"<<out.tracking_error
           <<",\"estimated_mass\":"<<out.dynamics.effective_mass<<",\"safe_braking\":"<<out.dynamics.safe_braking
           <<",\"dynamics_confidence\":"<<out.dynamics.confidence
           <<",\"acceleration_estimate\":"<<out.dynamics.acceleration<<",\"braking_estimate\":"<<out.dynamics.braking_acceleration
           <<",\"braking_sigma\":"<<out.dynamics.braking_sigma<<",\"braking_samples\":"<<out.dynamics.braking_samples
           <<",\"angular_model_gain\":"<<out.dynamics.angular_feedforward_gain
           <<",\"force_response_delay\":"<<out.dynamics.force_response_delay<<",\"torque_response_delay\":"<<out.dynamics.torque_response_delay
           <<",\"trajectory_generation\":"<<out.generation<<",\"replans\":"<<out.replans
           <<",\"estimator_confidence\":"<<controller_.state().confidence<<",\"twist_fused\":"<<controller_.state().fused
           <<",\"position_uncertainty\":"<<controller_.state().position_uncertainty
           <<",\"velocity_uncertainty\":"<<controller_.state().velocity_uncertainty
           <<",\"navigation_age\":"<<age<<",\"navigation_ready\":"<<(navigation_ready_?"true":"false")
           <<",\"boundary_brake\":"<<(boundary_brake?"true":"false");
        if (control_has_target_) {
            const auto angles=scoringAngles(sample.pose.pose,control_target_);
            const auto report=qualification(sample,control_target_,controller_.state(),ros::Time::now().toSec());
            log<<",\"qualification_minimum\":"<<report.minimum()<<",\"qualification_margins\":{";
            for(size_t i=0;i<report.names.size();++i){if(i)log<<",";log<<"\""<<report.names[i]<<"\":"<<report.margins[i];}
            log<<"}";
            log<<",\"position_error\":"<<positionError(sample.pose.pose,control_target_.pose.pose)
               <<",\"centering_error\":"<<angles.centering<<",\"roll_error\":"<<angles.roll
               <<",\"projected_roll_error\":"<<angles.projected_roll<<",\"roll_conditioning\":"<<angles.conditioning;
        }
        log<<"}";
        ROS_INFO_STREAM(log.str());
    }

    void controlLoop() {
        double previous_tick=-1,last_log=-1,missing_since=-1,recovery_since=-1,invalid_since=-1;
        auto last_tick_wall=ros::WallTime::now();
        auto missing_wall=ros::WallTime::now();
        unsigned last_sequence=0,last_generation=0;
        double last_dynamics=-1,last_allocation_event=-1;bool last_saturation=false;
        bool recovering=true;
        wrench_control::Mode previous_mode=wrench_control::Mode::Recover;
        try {
            while (ros::ok() && !control_exit_) {
                {
                    std::lock_guard<std::mutex> lock(control_mutex_);
                    const double now=ros::Time::now().toSec();
                    if (!wrench_active_) {
                        previous_tick=-1; last_tick_wall=ros::WallTime::now();
                    } else {
                        if (!running() && !(finishing_goal_&&!stopped_&&now<mission_started_.load()+mission_limit_)) beginEmergencyUnlocked();
                        if (emergency_ && (now>=emergency_sim_end_ || ros::WallTime::now().toSec()>=emergency_wall_end_)) {
                            wrench_active_=false; emergency_done_=true; zeroWrench();
                            ROS_WARN("V17 controlled-stop window ended; physical rest not guaranteed");
                        } else if (previous_tick>=0 && now<previous_tick) {
                            throw std::runtime_error("Simulation clock moved backwards");
                        } else if (previous_tick<0 || now-previous_tick>=0.02) {
                            previous_tick=now; last_tick_wall=ros::WallTime::now();
                            ib2_msgs::Navigation sample; unsigned sequence;
                            if (!navigation(sample,sequence)) {
                                leg_degraded_=true; navigation_ready_=false; recovering=true; recovery_since=-1;
                                zeroWrench();
                                if (missing_since<0) {
                                    missing_since=now; missing_wall=ros::WallTime::now();
                                    ROS_WARN("V17 feedback degraded: zero command while waiting for fresh navigation");
                                }
                                if (emergency_) { wrench_active_=false; emergency_done_=true; }
                                else if (now-missing_since>1.0 || (ros::WallTime::now()-missing_wall).toSec()>navigation_timeout_wall_)
                                    throw std::runtime_error("Sustained navigation loss; no verified blind-stop mechanism");
                            } else {
                                if (envelope_.enabled && sample.pose.header.frame_id!=boundary_frame_)
                                    throw std::runtime_error("Navigation frame does not match verified boundary frame");
                                if (missing_since>=0) { controller_reseed_=true; missing_since=-1; }
                                tf::Quaternion q; tf::quaternionMsgToTF(sample.pose.pose.orientation,q); q.normalize();
                                const auto position=point(sample.pose.pose);
                                if (sequence!=last_sequence) {
                                    const double stamp=sample.pose.header.stamp.isZero()?now:sample.pose.header.stamp.toSec();
                                    tf::Vector3 nv(sample.twist.linear.x,sample.twist.linear.y,sample.twist.linear.z);
                                    tf::Vector3 nw(sample.twist.angular.x,sample.twist.angular.y,sample.twist.angular.z);
                                    if(nav_linear_frame_=="body")nv=tf::quatRotate(q,nv);
                                    if(nav_angular_frame_=="body")nw=tf::quatRotate(q,nw);
                                    const bool valid=controller_.observe(position,q,stamp,control_config_,nv,nw,control_config_.navigation_verified);
                                    last_sequence=sequence;
                                    if (!valid) {
                                        leg_degraded_=true; recovering=true; recovery_since=-1;
                                        if (invalid_since<0) invalid_since=now;
                                        if (now-invalid_since>1.0) throw std::runtime_error("Persistent invalid pose derivatives");
                                    } else invalid_since=-1;
                                }
                                if (controller_reseed_) { recovering=true; recovery_since=-1; controller_reseed_=false; }
                                if (!controller_.ready()) { recovering=true; recovery_since=-1; }
                                if (recovering && controller_.ready()) {
                                    if (recovery_since<0) recovery_since=now;
                                    if (now-recovery_since>=0.40 && controller_.velocity().length()<0.03 && controller_.angularVelocity().length()<0.06) {
                                        recovering=false;
                                        ROS_INFO("V17 navigation recovered; resuming bounded control");
                                    }
                                }
                                navigation_ready_=!recovering;
                                const auto velocity=controller_.velocity();
                                const double speed=velocity.length();
                                auto stopping_config=control_config_;stopping_config.braking=std::min(control_config_.braking,controller_.dynamics().safe_braking);
                                const double stopping_speed=speed+2*controller_.state().velocity_uncertainty;
                                const auto projected=position+(speed>1e-6 ? velocity*(wrench_control::stoppingDistance(stopping_speed,stopping_config)/speed) : tf::Vector3(0,0,0));
                                auto inflated=envelope_;inflated.clearance+=2*controller_.state().position_uncertainty;
                                const bool boundary_brake=!inflated.segmentFree(position,projected);
                                if (!envelope_.inside(position)) {
                                    stopped_=true; beginEmergencyUnlocked();
                                    ROS_ERROR_THROTTLE(1.0,"Measured pose outside verified region: braking with fresh feedback");
                                }
                                double capture_limit=.015;bool geometry_valid=true;
                                if(control_has_target_){
                                    const auto angles=scoringAngles(sample.pose.pose,control_target_);
                                    const double limit=std::min(control_target_.radius*band_margin_,control_target_.is_goal?goal_position_tolerance_:position_tolerance_);
                                    capture_limit=std::max(.005,limit-(target_position_-point(control_target_.pose.pose)).length());
                                    geometry_valid=positionError(sample.pose.pose,control_target_.pose.pose)<=limit&&
                                        angles.centering<=control_target_.centering_limit*band_margin_&&angles.roll<=control_target_.roll_limit*band_margin_&&
                                        angleError(sample.pose.pose,control_target_.pose.pose)<=angle_tolerance_;
                                }
                                controller_.setGeometryValid(geometry_valid);
                                const auto out=controller_.command(position,q,target_position_,target_attitude_,control_config_,
                                    now,control_has_target_&&control_target_.is_goal,judgment_hold_,
                                    recovering || forced_recovery_ || boundary_brake,emergency_,capture_limit,envelope_);
                                if(recovering||forced_recovery_||boundary_brake||out.replans>0||out.mode==wrench_control::Mode::Recover)leg_degraded_=true;
                                if(out.generation!=last_generation){
                                    ROS_INFO("V17_TRAJECTORY generation=%u remaining=%.3f",out.generation,out.remaining_time);
                                    if(out.replans>0)leg_degraded_=true;
                                    last_generation=out.generation;
                                    if(!first_trajectory_&&control_has_target_){first_trajectory_=true;ROS_INFO("V17_INIT_12 FIRST_TRAJECTORY_STARTED");}
                                }
                                if(out.mode!=previous_mode){ROS_INFO("V17_STATE from=%s to=%s reason=%s",wrench_control::modeName(previous_mode),wrench_control::modeName(out.mode),out.reason);previous_mode=out.mode;}
                                const bool saturated=out.force_budget+out.torque_budget>0.98;
                                if(saturated!=last_saturation&&now-last_allocation_event>=0.25){last_allocation_event=now;ROS_INFO("V17_ALLOCATOR saturated=%d force_fraction=%.3f torque_fraction=%.3f",saturated,out.force_budget,out.torque_budget);last_saturation=saturated;}
                                if(now-last_dynamics>=2){ROS_INFO("V17_DYNAMICS mass=%.4f acceleration=%.4f safe_braking=%.4f samples=%u",out.dynamics.effective_mass,out.dynamics.acceleration,out.dynamics.safe_braking,out.dynamics.braking_samples);last_dynamics=now;}
                                if (!wrench_pub_.getNumSubscribers()) throw std::runtime_error("Wrench subscriber disconnected");
                                geometry_msgs::WrenchStamped msg;
                                msg.header.stamp=ros::Time::now(); msg.header.frame_id="body";
                                tf::vector3TFToMsg(out.force,msg.wrench.force); tf::vector3TFToMsg(out.torque,msg.wrench.torque);
                                // Audit the exact body-frame values passed to the publisher; no
                                // command scaling or slew is permitted after this point.
                                const tf::Vector3 published_force(msg.wrench.force.x,msg.wrench.force.y,msg.wrench.force.z);
                                const tf::Vector3 published_torque(msg.wrench.torque.x,msg.wrench.torque.y,msg.wrench.torque.z);
                                if(!wrench_control::brakingSatisfied(published_force,published_torque,out.braking,control_config_))
                                    throw std::runtime_error("Published wrench violates braking reservation");
                                wrench_pub_.publish(msg);
                                if(compact_calibration_&&now-last_calibration_>=.10){
                                    last_calibration_=now;
                                    ROS_INFO_STREAM("V17_CAL_SAMPLE "<<std::fixed<<std::setprecision(6)
                                        <<msg.header.stamp.toSec()<<" "<<controller_.state().timestamp<<" "
                                        <<jsonVector(tf::quatRotate(q,published_force))<<" "
                                        <<jsonVector(controller_.velocity())<<" "<<out.torque_budget<<" "
                                        <<int(out.capturing)<<" "<<jsonVector(published_torque)<<" "
                                        <<wrench_control::jsonQuaternion(q));
                                }
                                if (now-last_log>=.25) {
                                    const double age=sample.pose.header.stamp.isZero()?0:(ros::Time::now()-sample.pose.header.stamp).toSec();
                                    logControl(sample,q,out,age,boundary_brake); last_log=now; previous_mode=out.mode;
                                }
                                if (emergency_ && controller_.ready() && speed<0.015 && controller_.angularVelocity().length()<0.025) {
                                    emergency_done_=true; wrench_active_=false; zeroWrench();
                                    ROS_INFO("V17 controlled stop reached measured low velocities");
                                }
                            }
                        } else if ((ros::WallTime::now()-last_tick_wall).toSec()>clock_stall_timeout_wall_) {
                            throw std::runtime_error("Simulation clock stalled during wrench control");
                        }
                    }
                }
                ros::WallDuration(0.002).sleep();
            }
        } catch (const std::exception& e) {
            stopped_=true; navigation_ready_=false;
            ROS_ERROR_STREAM("V17 control fault: "<<e.what());
        }
        disableWrench();
    }
    bool controller_reseed_=false;

    ros::Subscriber navigation_sub_;
    std::mutex navigation_mutex_;
    ib2_msgs::Navigation navigation_;
    ros::WallTime navigation_received_;
    unsigned navigation_sequence_ = 0;

    bool running() const {
        const double deadline = mission_deadline_.load();
        return ros::ok() && !stopped_ && (deadline == 0.0 || ros::Time::now().toSec() < deadline);
    }

    void cancelActions() {
        std::lock_guard<std::mutex> lock(action_mutex_);
        if (judging_) checkpoint_.cancelGoal();
        requestEmergency();
    }

    bool pause(double seconds) {
        const auto end = ros::Time::now() + ros::Duration(seconds);
        auto previous = ros::Time::now();
        auto last_tick = ros::WallTime::now();
        while (running() && ros::Time::now() < end) {
            if (ros::Time::now() != previous) {
                previous = ros::Time::now();
                last_tick = ros::WallTime::now();
            }
            if ((ros::WallTime::now() - last_tick).toSec() > clock_stall_timeout_wall_)
                throw std::runtime_error("Simulation clock stalled");
            ros::WallDuration(0.01).sleep();
        }
        return running();
    }

    template<class Service>
    bool call(ros::ServiceClient& client, Service& service) {
        const auto service_began=ros::Time::now();
        const auto available_until = ros::WallTime::now() + ros::WallDuration(server_timeout_);
        while (running() && !client.exists()) {
            if (ros::WallTime::now() >= available_until) {
                ROS_ERROR_STREAM("Service unavailable: " << client.getService());
                return false;
            }
            ros::WallDuration(0.05).sleep();
        }
        if (!running()) return false;
        // ROS1 service calls have no cancellation API. Keep the callback responsive,
        // never retry a timed-out call, and halt this mission if its outcome is unknown.
        std::packaged_task<std::pair<bool, Service>()> task([client, service]() mutable {
            const bool ok = client.call(service);
            return std::make_pair(ok, service);
        });
        auto result = task.get_future();
        std::thread(std::move(task)).detach();
        const auto deadline = ros::WallTime::now() + ros::WallDuration(service_timeout_);
        while (result.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
            if (!running()) return false;
            if (ros::WallTime::now() >= deadline) {
                stopped_ = true;
                ROS_ERROR_STREAM("Service call timed out; outcome unknown, mission halted: " << client.getService());
                return false;
            }
            ros::WallDuration(0.05).sleep();
        }
        auto reply = result.get();
        if (!reply.first) {
            ROS_ERROR_STREAM("Service transport failed: " << client.getService());
            return false;
        }
        service = reply.second;
        ROS_INFO_STREAM("V17_SERVICE name="<<client.getService()<<" simulation_seconds="<<(ros::Time::now()-service_began).toSec());
        ROS_INFO_STREAM(client.getService() << ": success=" << service.response.success
                        << " message=" << service.response.message);
        return running() && service.response.success;
    }

    void notifyMissionEnded() {
        if(finish_attempted_.exchange(true))return;
        ROS_WARN("V17_FINALIZE mission_complete=%d; reporting end of attempt",static_cast<int>(mission_complete_.load()));
        const auto until=ros::WallTime::now()+ros::WallDuration(service_timeout_);
        while(ros::ok()&&!finish_service_.exists()&&ros::WallTime::now()<until)ros::WallDuration(0.05).sleep();
        if(!ros::ok()||!finish_service_.exists()){ROS_ERROR("V17_FINISH unavailable; node will shut down");return;}
        auto client=finish_service_;
        std::packaged_task<std::pair<bool,krpc_ib2_msgs::MissionFinished>()> task([client]()mutable{
            krpc_ib2_msgs::MissionFinished service;
            const bool ok=client.call(service);return std::make_pair(ok,service);
        });
        auto result=task.get_future();std::thread(std::move(task)).detach();
        while(ros::ok()&&ros::WallTime::now()<until&&result.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready)
            ros::WallDuration(0.02).sleep();
        if(result.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready){ROS_ERROR("V17_FINISH outcome unknown; no duplicate retry");return;}
        try{const auto reply=result.get();ROS_INFO_STREAM("V17_FINISH transport="<<reply.first<<" accepted="<<reply.second.response.success<<" message="<<reply.second.response.message);}
        catch(const std::exception& error){ROS_ERROR_STREAM("V17_FINISH exception: "<<error.what());}
    }

    static std::vector<double> array(const boost::property_tree::ptree& tree) {
        std::vector<double> result;
        if (!tree.data().empty()) throw std::runtime_error("Expected numeric array");
        for (const auto& item : tree) {
            if (!item.first.empty() || !item.second.empty()) throw std::runtime_error("Expected numeric array elements");
            const double value = item.second.get_value<double>();
            if (!std::isfinite(value)) throw std::runtime_error("Non-finite checkpoint coordinate");
            result.push_back(value);
        }
        return result;
    }

    static double level3Limit(const boost::property_tree::ptree& bands, const char* field) {
        for (const auto& item : bands) {
            if (item.second.get<int>("level") == 3) {
                const double value = item.second.get<double>(field);
                if (std::isfinite(value) && value > 0) return value;
            }
        }
        throw std::runtime_error("Missing or invalid Level-3 scoring band");
    }

    std::vector<CheckpointTarget> resolve(int& goal_id) {
        krpc_ib2_msgs::CheckPoints service;
        if (!call(checkpoints_service_, service)) return {};
        boost::property_tree::ptree root;
        std::istringstream input(service.response.message);
        boost::property_tree::read_json(input, root);
        goal_id = root.get<int>("goalpoint_id");
        std::vector<CheckpointTarget> targets;
        std::set<int> ids;
        for (const auto& item : root.get_child("checkpoints")) {
            const auto& cp = item.second;
            auto id = cp.get_optional<int>("checkpoint_id");
            if (!id) id = cp.get_optional<int>("checkpointid");
            if (!id) id = cp.get_optional<int>("id");
            if (!item.first.empty()) throw std::runtime_error("checkpoints must be an array");
            if (!id || *id < 0 || !ids.insert(*id).second)
                throw std::runtime_error("Missing, invalid or duplicate checkpoint ID");
            auto p = array(cp.get_child("position"));
            auto q = array(cp.get_child("attitude.quaternion"));
            if (p.size() != 3 || q.size() != 4) throw std::runtime_error("Invalid position/quaternion length");
            const double norm = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
            if (!std::isfinite(norm) || norm < 1e-8) throw std::runtime_error("Invalid quaternion norm");
            for (auto& value : q) value /= norm;
            CheckpointTarget target;
            target.checkpoint_id = *id;
            target.is_goal = *id == goal_id;
            const auto marker = array(cp.get_child("marker_pose.position"));
            if (marker.size() != 3) throw std::runtime_error("Invalid marker position");
            std::copy(marker.begin(), marker.end(), target.marker.begin());
            target.radius = level3Limit(cp.get_child("score_bands"), "radius");
            target.centering_limit = level3Limit(cp.get_child("attitude.centering_bands"), "angle");
            target.roll_limit = level3Limit(cp.get_child("attitude.roll_bands"), "angle");
            target.pose.pose.position.x = p[0];
            target.pose.pose.position.y = p[1];
            target.pose.pose.position.z = p[2];
            target.pose.pose.orientation.x = q[0];
            target.pose.pose.orientation.y = q[1];
            target.pose.pose.orientation.z = q[2];
            target.pose.pose.orientation.w = q[3];
            targets.push_back(target);
        }
        if (targets.empty() || !ids.count(goal_id)) throw std::runtime_error("No checkpoints or missing goal target");
        return targets;
    }

    template<class Client>
    bool waitServer(Client& client, const char* name) {
        const auto deadline = ros::WallTime::now() + ros::WallDuration(server_timeout_);
        while (running() && !client.isServerConnected()) {
            if (ros::WallTime::now() >= deadline) {
                ROS_ERROR("Action server unavailable: %s", name);
                return false;
            }
            ros::WallDuration(0.05).sleep();
        }
        return running();
    }

    template<class Client>
    bool waitAction(Client& client, double timeout, const char* name, const CheckpointTarget* target = nullptr) {
        double last_log = -1.0;
        const auto deadline = ros::Time::now() + ros::Duration(timeout);
        auto last_sim = ros::Time::now();
        auto last_tick = ros::WallTime::now();
        while (running()) {
            if (ros::Time::now() != last_sim) {
                last_sim = ros::Time::now();
                last_tick = ros::WallTime::now();
            }
            if (target) {
                ib2_msgs::Navigation sample; unsigned seq;
                if (!navigation_ready_ || !navigation(sample,seq) || !poseQualifies(sample,*target)) {
                    if (!judgment_breached_) {
                        ROS_WARN("CP %d Level-3 margin breached during judgment; correcting to nominal pose",target->checkpoint_id);
                        // The API does not guarantee rollback on cancel. Correct
                        // once to nominal, then await the authoritative result.
                        setWrenchTarget(target->pose.pose,target);
                        setJudgmentHold(true);
                    }
                    judgment_breached_=true;
                }
            }
            if (target && ros::Time::now().toSec()-last_log >= 0.5) {
                logPose(*target, "judging");
                last_log = ros::Time::now().toSec();
            }
            if (client.getState().isDone()) {
                if (client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) return true;
                if (client.getState() == actionlib::SimpleClientGoalState::LOST) stopped_ = true;
                ROS_ERROR_STREAM(name << " ended with " << client.getState().toString()
                                 << ": " << client.getState().getText());
                return false;
            }
            if (!client.isServerConnected() || ros::Time::now() >= deadline ||
                (ros::WallTime::now() - last_tick).toSec() > clock_stall_timeout_wall_) {
                ROS_ERROR("%s timed out or disconnected; cancelling and halting mission", name);
                stopped_ = true;
                break;
            }
            ros::WallDuration(0.05).sleep();
        }
        client.cancelGoal();
        return false;
    }

    bool move(const CheckpointTarget& target, const geometry_msgs::Pose& command_pose) {
        const auto initial=actualPose();
        auto map=envelope_;
        {std::lock_guard<std::mutex> lock(control_mutex_);map.clearance+=std::max(0.02,2*controller_.state().position_uncertainty);}
        const auto path=map.path(point(initial),point(command_pose));
        if(path.empty())throw std::runtime_error("No collision-free transition in verified envelope");
        if(path.size()>1){leg_degraded_=true;ROS_INFO("V17_DETOUR checkpoint=%d segments=%zu",target.checkpoint_id,path.size());}
        const double until=capture_deadline_;
        if(until<=ros::Time::now().toSec())return false;
        for(size_t segment=0;segment<path.size();++segment){
            const bool final_segment=segment+1==path.size();auto waypoint=command_pose;
            waypoint.position.x=path[segment].x();waypoint.position.y=path[segment].y();waypoint.position.z=path[segment].z();
            setWrenchTarget(waypoint,final_segment?&target:nullptr);
            double last_log=-1,best=std::numeric_limits<double>::infinity(),progress=ros::Time::now().toSec();
            bool arrived=false;
            while(running()&&ros::Time::now().toSec()<until){
                if(final_segment&&stableSample(target))return true;
                ib2_msgs::Navigation sample;unsigned seq;
                if(navigation_ready_&&navigation(sample,seq)){
                    if(ros::Time::now().toSec()>=motion_deadline_&&positionError(sample.pose.pose,waypoint)>.12){
                        ROS_WARN("V17_MOTION_TIMEOUT checkpoint=%d committed motion allowance exhausted",target.checkpoint_id);return false;}
                    if(!final_segment){std::lock_guard<std::mutex> lock(control_mutex_);
                        if(positionError(sample.pose.pose,waypoint)<0.015&&controller_.velocity().length()<0.012&&
                           angleError(sample.pose.pose,waypoint)<0.10&&controller_.angularVelocity().length()<0.03){arrived=true;break;}}
                    if(ros::Time::now().toSec()-last_log>=0.5){
                        last_log=ros::Time::now().toSec();logPose(target,"wrench approach");
                        const double error=positionError(sample.pose.pose,waypoint)+0.15*angleError(sample.pose.pose,waypoint);
                        if(error<best-0.002){best=error;progress=last_log;}
                        const bool in_region=positionError(sample.pose.pose,target.pose.pose)<
                            std::min(target.radius*band_margin_,target.is_goal?goal_position_tolerance_:position_tolerance_);
                        if(in_region)progress=last_log;
                        if(!in_region&&positionError(sample.pose.pose,waypoint)>.12&&last_log-progress>15.0){ROS_WARN("CP %d transit stalled for 15s",target.checkpoint_id);break;}
                    }
                }
                if(!pause(0.02))return false;
            }
            if(!arrived)break;
        }
        leg_degraded_=true;
        ROS_WARN("CP %d approach budget exhausted; preserving local recovery and judge reserve",target.checkpoint_id);
        return false;
    }

    bool judgment_breached_=false;
    bool judge(const CheckpointTarget& target) {
        const int id=target.checkpoint_id;
        if (awarded_bands_.count(id)) return true;
        if (leg_deadline_-ros::Time::now().toSec()<1.5) return false;
        if (!waitServer(checkpoint_,"/event/checkpoint_passed")) return false;
        ib2_msgs::Navigation sample; unsigned seq;
        if (!navigation_ready_ || !navigation(sample,seq) || !poseQualifies(sample,target)) return false;
        krpc_ib2_msgs::CheckpointPassedGoal goal; goal.checkpoint_id=id;
        judgment_breached_=false; setJudgmentHold(true);
        {
            std::lock_guard<std::mutex> lock(action_mutex_);
            if (!running()) return false;
            judging_=true; checkpoint_.sendGoal(goal);
        }
        const double judge_started=ros::Time::now().toSec();
        const bool done=waitAction(checkpoint_,std::min(judge_timeout_,std::max(0.0,leg_deadline_-ros::Time::now().toSec())),"Checkpoint judgement",&target);
        std::lock_guard<std::mutex> lock(action_mutex_);
        judging_=false;
        const auto result=checkpoint_.getResult();
        if (!done || !result) {
            stopped_=true; requestEmergency();
            ROS_ERROR("Judgment outcome unavailable; refusing an ambiguous retry");
            return false;
        }
        const double latency=ros::Time::now().toSec()-judge_started;
        if(latency>0&&latency<judge_timeout_)judge_latency_=.8*judge_latency_+.2*latency;
        ROS_INFO("V17_JUDGE_TIMING checkpoint=%d latency=%.3f",id,latency);
        ROS_INFO_STREAM("Checkpoint "<<id<<": "<<result->message);
        if (!result->success) return false;
        int band=0;
        std::smatch match;
        static const std::regex pattern("(?:^|[^A-Za-z_])band[[:space:]]*=[[:space:]]*([1-3])(?:$|[^0-9])");
        if (std::regex_search(result->message,match,pattern)) band=std::stoi(match[1].str());
        awarded_bands_[id]=band;
        if (band!=3) {
            all_level3_=false;
            ROS_WARN("CP %d accepted with band=%d (0=unreported). No rejudge: local API forbids upgrading passed checkpoints",id,band);
        }
        ROS_INFO("V17_AWARD checkpoint=%d band=%d margin_breached=%d",id,band,judgment_breached_);
        return true;
    }

    void navigationCallback(const ib2_msgs::Navigation::ConstPtr& message) {
        std::lock_guard<std::mutex> lock(navigation_mutex_);
        if (!message->pose.header.stamp.isZero() && !navigation_.pose.header.stamp.isZero() &&
            message->pose.header.stamp <= navigation_.pose.header.stamp) return;
        navigation_ = *message;
        navigation_received_ = ros::WallTime::now();
        navigation_sim_received_ = ros::Time::now().toSec();
        ++navigation_sequence_;
    }

    static double positionError(const geometry_msgs::Pose& a, const geometry_msgs::Pose& b) {
        return std::hypot(std::hypot(a.position.x-b.position.x, a.position.y-b.position.y), a.position.z-b.position.z);
    }

    static double angleError(const geometry_msgs::Pose& a, const geometry_msgs::Pose& b) {
        const auto& q = a.orientation;
        const auto& r = b.orientation;
        const double nq = std::hypot(std::hypot(q.x,q.y), std::hypot(q.z,q.w));
        const double nr = std::hypot(std::hypot(r.x,r.y), std::hypot(r.z,r.w));
        if (!std::isfinite(nq) || !std::isfinite(nr) || nq < 1e-8 || nr < 1e-8)
            return std::numeric_limits<double>::infinity();
        const double dot = (q.x*r.x+q.y*r.y+q.z*r.z+q.w*r.w)/(nq*nr);
        return 2.0 * std::acos(std::min(1.0, std::abs(dot)));
    }

    static double magnitude(const geometry_msgs::Vector3& v) {
        return std::hypot(std::hypot(v.x,v.y),v.z);
    }

    bool navigation(ib2_msgs::Navigation& sample, unsigned& sequence) {
        std::lock_guard<std::mutex> lock(navigation_mutex_);
        if (navigation_received_.isZero() ||
            (ros::WallTime::now()-navigation_received_).toSec() > navigation_timeout_wall_ ||
            ros::Time::now().toSec()-navigation_sim_received_ > 0.25 ||
            navigation_.status.status == ib2_msgs::NavigationStatus::NAV_OFF) return false;
        if (!navigation_.pose.header.stamp.isZero()) {
            const double age=(ros::Time::now()-navigation_.pose.header.stamp).toSec();
            if (age>0.35 || age < -0.05) return false;
        }
        sample = navigation_;
        sequence = navigation_sequence_;
        const auto& p = sample.pose.pose.position;
        return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
               std::isfinite(angleError(sample.pose.pose, sample.pose.pose)) &&
               std::isfinite(magnitude(sample.twist.linear)) && std::isfinite(magnitude(sample.twist.angular));
    }

    geometry_msgs::Pose actualPose() {
        const auto deadline = ros::WallTime::now() + ros::WallDuration(server_timeout_);
        ib2_msgs::Navigation sample;
        unsigned sequence;
        while (running() && ros::WallTime::now() < deadline) {
            if (navigation(sample, sequence)) return sample.pose.pose;
            ros::WallDuration(0.05).sleep();
        }
        throw std::runtime_error("Fresh valid navigation unavailable");
    }

    double travelEstimate(const geometry_msgs::Pose& a,const geometry_msgs::Pose& b,bool reserve=false) const {
        auto map=envelope_;map.clearance+=0.02;
        const auto path=map.path(point(a),point(b));
        if(path.empty())return std::numeric_limits<double>::infinity();
        double total=0;auto previous=point(a);
        for(size_t i=0;i<path.size();++i){
            const double d=(path[i]-previous).length(),angle=i==0?angleError(a,b):0;
            const double overhead=edge_overhead_+stable_duration_+1.0+(i+1==path.size()?expected_capture_:0);
            total+=reserve?route_time_.reserve(d,angle,control_config_,overhead):route_time_.expected(d,angle,control_config_,overhead);
            previous=path[i];
        }
        return total;
    }
    void calibrateTravel(const geometry_msgs::Pose& from,const geometry_msgs::Pose& to,double elapsed) {
        const bool clean=!leg_degraded_&&!judgment_breached_;
        route_time_.learn(positionError(from,to),angleError(from,to),control_config_,edge_overhead_+stable_duration_+1.0+expected_capture_,elapsed,clean);
        ROS_INFO("V17_CALIBRATION measured=%.3f clean=%d next_expected=%.3f",elapsed,clean,travelEstimate(from,to));
    }

    judge_geometry::Angles scoringAngles(const geometry_msgs::Pose& pose, const CheckpointTarget& target) {
        const auto& p = pose.position;
        const auto& q = pose.orientation;
        const auto& t = target.pose.pose.orientation;
        return judge_geometry::evaluate({{p.x,p.y,p.z}}, {{q.x,q.y,q.z,q.w}},
                                        target.marker, {{t.x,t.y,t.z,t.w}});
    }

    void logPose(const CheckpointTarget& target, const char* phase) {
        ib2_msgs::Navigation sample;
        unsigned sequence;
        if (!navigation(sample, sequence)) {
            ROS_WARN("CP %d %s: navigation unavailable", target.checkpoint_id, phase);
            return;
        }
        const auto angles = scoringAngles(sample.pose.pose,target);
        ROS_INFO("CP %d %s: distance=%.4f m centering=%.3f deg roll=%.3f deg linear=%.4f angular=%.4f",
                 target.checkpoint_id, phase, positionError(sample.pose.pose,target.pose.pose),
                 angles.centering, angles.roll, magnitude(sample.twist.linear), magnitude(sample.twist.angular));
    }

    // Only the mission callback owns this window; navigation updates are copied under lock.
    struct StabilityWindow {
        double since = -1.0;
        double last = -1.0;
        unsigned sequence = 0;
    };
    StabilityWindow stability_;
    double last_qualification_log_=-1;

    wrench_control::Qualification qualification(const ib2_msgs::Navigation& sample,const CheckpointTarget& target,
                                               const wrench_control::RobotState& state,double now) {
        wrench_control::Qualification report;
        const auto scoring=scoringAngles(sample.pose.pose,target);
        const double position_limit=std::min(target.radius*band_margin_,target.is_goal?goal_position_tolerance_:position_tolerance_);
        const double angle=angleError(sample.pose.pose,target.pose.pose);
        report.set(0,state.valid?std::max(0.0,now-state.timestamp):1.0,.25);
        report.set(1,positionError(sample.pose.pose,target.pose.pose),position_limit);
        report.set(2,scoring.centering,target.centering_limit*band_margin_);
        report.set(3,scoring.roll,target.roll_limit*band_margin_);
        report.set(4,angle,angle_tolerance_);
        const bool conditioned=scoring.conditioning>=1e-3 ||
            (angle<=.025&&scoring.projected_roll<=std::min(2.0,target.roll_limit*band_margin_));
        report.set(5,conditioned?0:2,1);
        report.set(6,state.velocity_world.length(),linear_tolerance_);
        report.set(7,state.angular_velocity_body.length(),angular_tolerance_);
        const double horizon=.20;
        auto predicted=sample.pose.pose;
        const auto forecast=point(predicted)+state.velocity_world*horizon;
        predicted.position.x=forecast.x();predicted.position.y=forecast.y();predicted.position.z=forecast.z();
        tf::Quaternion measured;tf::quaternionMsgToTF(sample.pose.pose.orientation,measured);
        tf::quaternionTFToMsg(measured*wrench_control::rotation(state.angular_velocity_body*horizon),predicted.orientation);
        const auto predicted_angles=scoringAngles(predicted,target);
        report.set(8,(forecast-point(target.pose.pose)).length(),position_limit);
        report.set(9,predicted_angles.centering,target.centering_limit*band_margin_);
        report.set(10,predicted_angles.roll,target.roll_limit*band_margin_);
        return report;
    }
    const char* qualificationReason(const ib2_msgs::Navigation& sample,const CheckpointTarget& target) {
        std::lock_guard<std::mutex> lock(control_mutex_);
        return qualification(sample,target,controller_.state(),ros::Time::now().toSec()).reason();
    }
    bool poseQualifies(const ib2_msgs::Navigation& sample,const CheckpointTarget& target){return std::string(qualificationReason(sample,target))=="ok";}

    bool stableSample(const CheckpointTarget& target) {
        const double stable_required = target.is_goal ? goal_stable_duration_ : stable_duration_;
        ib2_msgs::Navigation sample;
        unsigned sequence;
        if (!navigation_ready_ || !navigation(sample, sequence)) stability_.since = -1.0;
        else if (sequence != stability_.sequence) {
            stability_.sequence = sequence;
            const double now = ros::Time::now().toSec();
            if (stability_.last < 0 || now-stability_.last > 0.25 || now < stability_.last) stability_.since = -1.0;
            stability_.last = now;
            const bool stable=poseQualifies(sample,target);
            if (!stable) {
                stability_.since=-1.0;
                if(now-last_qualification_log_>=1.0){
                    ROS_INFO("V17_QUALIFY checkpoint=%d reject=%s pose_error=%.4f",target.checkpoint_id,
                        qualificationReason(sample,target),positionError(sample.pose.pose,target.pose.pose));
                    last_qualification_log_=now;
                }
            }
            else if (stability_.since < 0.0) stability_.since = ros::Time::now().toSec();
            else if (now-stability_.since >= stable_required) return true;
        }
        return false;
    }

    bool settle(const CheckpointTarget& target, double seconds=-1) {
        if(seconds<0)seconds=settle_timeout_;
        const auto deadline = ros::Time(std::min(capture_deadline_,ros::Time::now().toSec()+seconds));
        double last_log = -1.0;
        while (running() && ros::Time::now() < deadline) {
            const double now = ros::Time::now().toSec();
            if (now-last_log >= 0.5) { logPose(target,"settling"); last_log=now; }
            if (stableSample(target)) return true;
            if (!pause(0.05)) return false;
        }
        logPose(target,"settling timeout");
        ROS_WARN("CP %d did not settle within configured tolerances; correction remains pending", target.checkpoint_id);
        return false;
    }

    double redirectTime() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        return controller_.velocity().length()/control_config_.braking+
               controller_.angularVelocity().length()/control_config_.angular_braking;
    }
    mission_policy::LegBudget budgetFor(const geometry_msgs::Pose& from,const CheckpointTarget& target,
                                       const geometry_msgs::Pose& command,double available,double redirect) {
        const double overhead=edge_overhead_+stable_duration_+1.0;
        const double predicted=travelEstimate(from,command);
        if(!std::isfinite(predicted))return {};
        double motion=std::max(0.0,predicted-overhead-expected_capture_);
        if(positionError(from,command)<.12)motion=std::max(0.0,angleError(from,command)-.10)/.08;
        const double capture=target.is_goal?10.0:8.0;
        const double judge=std::max(1.0,std::min(3.0,judge_latency_+.5));
        return mission_policy::allocate(motion,redirect,capture,judge,2.0,available,move_timeout_);
    }
    double goalReserve(const geometry_msgs::Pose& from,const CheckpointTarget& goal) {
        const auto budget=budgetFor(from,goal,goal.pose.pose,1e6,0);
        return budget.feasible?budget.required+2.0:std::numeric_limits<double>::infinity();
    }
    bool completeCheckpoint(const CheckpointTarget& target, const geometry_msgs::Pose& command_pose) {
        leg_started_=false;
        const auto initial=actualPose();
        const auto started = ros::Time::now();
        const double available=mission_deadline_.load()-started.toSec()-pending_reserve_;
        const auto budget=budgetFor(initial,target,command_pose,available,redirectTime());
        if(!budget.feasible){
            ROS_WARN("V17_INFEASIBLE checkpoint=%d required=%.3f available=%.3f; target unchanged",target.checkpoint_id,budget.required,available);
            return false;
        }
        leg_degraded_=false;leg_started_=true;
        leg_deadline_=started.toSec()+budget.total;
        motion_deadline_=started.toSec()+budget.motion;
        judge_expected_=budget.judge;
        capture_deadline_=leg_deadline_-judge_expected_-2.0;
        ROS_INFO("V17_LEG checkpoint=%d required=%.3f total=%.3f motion_window=%.3f capture_expected=%.3f judge_expected=%.3f goal_reserve=%.3f",
            target.checkpoint_id,budget.required,budget.total,budget.motion,budget.capture,budget.judge,pending_reserve_);
        stability_ = StabilityWindow{};
        const bool local=positionError(initial,target.pose.pose)<0.12;
        if(local){
            setWrenchTarget(target.pose.pose,&target);
            {std::lock_guard<std::mutex> lock(control_mutex_);controller_.requestCapture();}
            ROS_INFO("V17_RECOVER checkpoint=%d active terminal capture; no transit restart",target.checkpoint_id);
            if(!settle(target,budget.motion+budget.capture))return false;
        }else if (!move(target, command_pose)) {
            ib2_msgs::Navigation sample;unsigned seq;
            if(!navigation_ready_||!navigation(sample,seq))return false;
            const double error=positionError(sample.pose.pose,target.pose.pose);
            if(error>0.12)return false;
            ROS_INFO("V17_RECOVER checkpoint=%d near target; qualifying without transit restart",target.checkpoint_id);
            {std::lock_guard<std::mutex> lock(control_mutex_);controller_.requestCapture();}
            stability_=StabilityWindow{};
            if(!settle(target,std::max(0.0,capture_deadline_-ros::Time::now().toSec())))return false;
        }
        const auto stable = ros::Time::now();
        bool passed = judge(target);
        if (!passed) {leg_degraded_=true;stability_ = StabilityWindow{};}
        if (!passed && running() && settle(target)) passed = judge(target);
        ROS_INFO("CP %d simulation seconds: motion_and_settling=%.3f judgment_and_retry=%.3f",
                 target.checkpoint_id,(stable-started).toSec(),(ros::Time::now()-stable).toSec());
        ROS_INFO("CP %d passed=%d elapsed=%.2f remaining=%.2f", target.checkpoint_id, passed,
                 (ros::Time::now()-started).toSec(), mission_deadline_.load()-ros::Time::now().toSec());
        if (passed && !target.is_goal) calibrateTravel(initial,command_pose,(ros::Time::now()-started).toSec());
        return passed;
    }

    void mission() {
        const auto clock_until=ros::WallTime::now()+ros::WallDuration(server_timeout_);
        while(ros::ok()&&ros::Time::now().isZero()&&ros::WallTime::now()<clock_until)ros::WallDuration(0.02).sleep();
        if(ros::Time::now().isZero())throw std::runtime_error("Simulation clock unavailable");
        ROS_INFO("V17_INIT_03 CLOCK_READY");
        bool builtin=true;ros::param::get("/platform_launch/ctl_only",builtin);
        if(builtin)throw std::runtime_error("Controller ownership configuration changed");
        ROS_INFO("V17_INIT_04 OWNERSHIP_VERIFIED ctl_only=false (configuration check)");
        // Include initialization/service latency in the hard deadline.
        mission_started_ = ros::Time::now().toSec();
        mission_deadline_ = mission_started_.load() + mission_limit_ - finish_margin_;
        krpc_ib2_msgs::MissionStart start_request;
        if(!call(start_service_,start_request))throw std::runtime_error("Mission start failed or timed out");
        ROS_INFO("V17_INIT_09 MISSION_STARTED");
        const auto connection_deadline=ros::WallTime::now()+ros::WallDuration(server_timeout_);
        while (running() && wrench_pub_.getNumSubscribers()==0 && ros::WallTime::now()<connection_deadline)
            ros::WallDuration(0.02).sleep();
        if (!running() || wrench_pub_.getNumSubscribers()==0)
            throw std::runtime_error("Wrench subscriber did not connect");
        ROS_INFO("V17_INIT_05 WRENCH_CONNECTED");
        const auto startup_pose=actualPose();ROS_INFO("V17_INIT_06 NAVIGATION_VALID");
        setWrenchTarget(startup_pose);
        const auto estimator_until=ros::WallTime::now()+ros::WallDuration(startup_timeout_wall_);
        while(running()&&!navigation_ready_&&ros::WallTime::now()<estimator_until)ros::WallDuration(0.02).sleep();
        if(!navigation_ready_)throw std::runtime_error("State estimator failed to become ready");
        ROS_INFO("V17_INIT_07 ESTIMATOR_READY");
        const auto services_until=ros::WallTime::now()+ros::WallDuration(server_timeout_);
        while(running()&&(!start_service_.exists()||!finish_service_.exists()||!checkpoints_service_.exists())&&ros::WallTime::now()<services_until)ros::WallDuration(0.02).sleep();
        if(!start_service_.exists()||!finish_service_.exists()||!checkpoints_service_.exists()||!waitServer(checkpoint_,"checkpoint"))throw std::runtime_error("Mission services unavailable");
        ROS_INFO("V17_INIT_08 SERVICES_READY");
        int goal_id = -1;
        const auto targets = resolve(goal_id);
        ROS_INFO("V17_INIT_10 CHECKPOINTS_PARSED count=%zu",targets.size());
        if(targets.size()>8)target_time_=hard_target_time_;
        CheckpointTarget goal;
        std::vector<CheckpointTarget> remaining;
        for (const auto& target : targets) {
            if (target.checkpoint_id == goal_id) goal = target;
            else remaining.push_back(target);
        }
        if (targets.empty()||remaining.size()>16) throw std::runtime_error("Unsupported checkpoint count (1 goal plus up to 16 checkpoints)");
        mission_policy::RetryLedger retries;
        std::map<int,int> attempts;
        while (running() && !remaining.empty()) {
            const auto planning_start=ros::WallTime::now();
            const auto current = actualPose();
            const double available_now=mission_deadline_.load()-ros::Time::now().toSec();
            const double redirect=redirectTime();
            std::vector<CheckpointTarget> candidates;
            for(const auto& cp:remaining){
                const double distance=positionError(current,cp.pose.pose);
                if(!retries.eligible(cp.checkpoint_id,awarded_bands_.size(),distance))continue;
                const auto budget=budgetFor(current,cp,cp.pose.pose,available_now-goalReserve(cp.pose.pose,goal),redirect);
                if(budget.feasible)candidates.push_back(cp);
                else ROS_INFO("V17_SKIP checkpoint=%d required=%.2f available_after_goal=%.2f",cp.checkpoint_id,budget.required,available_now-goalReserve(cp.pose.pose,goal));
            }
            if(candidates.empty()){ROS_WARN("V17_FALLBACK no feasible new checkpoint leg; preserving goal reserve");break;}
            ROS_INFO("Planning pose xyz=(%.4f,%.4f,%.4f) quaternion=(%.4f,%.4f,%.4f,%.4f)",
                     current.position.x,current.position.y,current.position.z,current.orientation.x,
                     current.orientation.y,current.orientation.z,current.orientation.w);
            std::vector<geometry_msgs::Pose> poses;
            std::vector<int> groups;
            for (size_t i=0; i<candidates.size(); ++i) {
                const auto& cp=candidates[i];
                poses.push_back(cp.pose.pose);
                groups.push_back(i);
                if(!enable_pose_offsets_||attempts[cp.checkpoint_id]||candidates.size()>12||envelope_.enabled)continue;
                std::vector<geometry_msgs::Pose> neighbors{current,goal.pose.pose};
                for(const auto& other:candidates)if(other.checkpoint_id!=cp.checkpoint_id)neighbors.push_back(other.pose.pose);
                const auto generated=pose_candidates::generate(cp.pose.pose,neighbors,0.012);
                std::vector<std::pair<double,geometry_msgs::Pose>> ranked;
                for(size_t k=1;k<generated.size();++k){
                    const auto& pose=generated[k];const auto angles=scoringAngles(pose,cp);
                    auto map=envelope_;map.clearance+=0.02;
                    if(!map.inside(point(pose))||angles.centering>cp.centering_limit*band_margin_-3.0||
                       angles.roll>cp.roll_limit*band_margin_-3.0||
                       positionError(pose,cp.pose.pose)>std::min(cp.radius*band_margin_,position_tolerance_)-0.02||
                       angleError(pose,cp.pose.pose)>angle_tolerance_*0.5)continue;
                    double outgoing=std::numeric_limits<double>::infinity();
                    for(const auto& next:neighbors)outgoing=std::min(outgoing,travelEstimate(pose,next));
                    const double rank=travelEstimate(current,pose)+outgoing;
                    if(std::isfinite(rank))ranked.push_back({rank,pose});
                }
                std::sort(ranked.begin(),ranked.end(),[](const auto& a,const auto& b){return a.first<b.first;});
                const size_t maximum=candidates.size()>10?2:4;
                for(size_t k=0;k<std::min(maximum,ranked.size());++k){poses.push_back(ranked[k].second);groups.push_back(i);}
            }
            const int start_index=poses.size();
            poses.push_back(current);
            poses.push_back(goal.pose.pose);
            std::vector<std::vector<double>> cost(poses.size(), std::vector<double>(poses.size()));
            for (size_t i=0; i<poses.size(); ++i)
                for (size_t j=0; j<poses.size(); ++j) {
                    cost[i][j]=travelEstimate(poses[i],poses[j]);
                    if (j==poses.size()-1) cost[i][j]+=goal_stable_duration_-stable_duration_;
                    if(i==static_cast<size_t>(start_index)&&j<groups.size())cost[i][j]+=redirect;
                }
            std::vector<int> order;
            try{order=bestPoseRoute(groups,candidates.size(),cost,0.35);}
            catch(const RouteBudgetExceeded&){
                ROS_WARN("V17_ROUTE grouped DP budget exceeded; trying nominal-only DP");
                std::vector<int> nominal;std::set<int> seen;
                for(size_t i=0;i<groups.size();++i)if(seen.insert(groups[i]).second)nominal.push_back(i);
                nominal.push_back(start_index);nominal.push_back(start_index+1);
                std::vector<int> ng(candidates.size());std::vector<std::vector<double>> nc(nominal.size(),std::vector<double>(nominal.size()));
                for(size_t i=0;i<ng.size();++i)ng[i]=i;
                for(size_t i=0;i<nominal.size();++i)for(size_t j=0;j<nominal.size();++j)nc[i][j]=cost[nominal[i]][nominal[j]];
                try{for(int i:bestPoseRoute(ng,candidates.size(),nc,0.35))order.push_back(nominal[i]);}
                catch(const RouteBudgetExceeded&){
                    std::set<int> used;int from=start_index;
                    while(used.size()<candidates.size()){
                        int best=-1;for(size_t i=0;i<candidates.size();++i)if(!used.count(i)&&(best<0||cost[from][nominal[i]]<cost[from][nominal[best]]))best=i;
                        if(best<0||!std::isfinite(cost[from][nominal[best]]))throw std::runtime_error("Greedy fallback has no feasible next edge");
                        used.insert(best);from=nominal[best];order.push_back(from);
                    }
                    if(!std::isfinite(cost[from].back()))throw std::runtime_error("Greedy fallback cannot reach goal");
                }
            }
            ROS_INFO("V17_ROUTE planning_wall_seconds=%.4f poses=%zu",(ros::WallTime::now()-planning_start).toSec(),groups.size());
            if(!route_announced_){route_announced_=true;ROS_INFO("V17_INIT_11 ROUTE_READY");}
            std::ostringstream route;
            double estimate=0;
            int previous=start_index;
            for (int index : order) {
                route << candidates[groups[index]].checkpoint_id << " ";
                estimate+=cost[previous][index];
                previous=index;
            }
            estimate+=cost[previous].back();
            ROS_INFO_STREAM("Selected estimated route: " << route.str() << "goal=" << goal_id << " seconds=" << estimate);
            const double available=mission_deadline_.load()-ros::Time::now().toSec();
            int selected=order.front();
            if(estimate>available||candidates.size()!=remaining.size()){
                // Full completion is no longer estimated feasible. Prefer an
                // actually reachable checkpoint while retaining the goal leg.
                std::vector<mission_policy::LegBudget> feasible_legs;
                for(size_t i=0;i<groups.size();++i){const auto& cp=candidates[groups[i]];
                    feasible_legs.push_back(budgetFor(current,cp,poses[i],available-goalReserve(poses[i],goal),redirect));}
                selected=mission_policy::shortestFeasible(feasible_legs);
                if(selected<0){ROS_WARN("V17_FALLBACK no feasible partial-route transition; target unchanged");break;}
                ROS_WARN("V17_PARTIAL_PLAN full_route=%.2f available=%.2f; selecting feasible shortest leg",estimate,available);
            }
            const auto target=candidates[groups[selected]];
            const auto command_pose=poses[selected];
            pending_reserve_=goalReserve(command_pose,goal);
            pending_expected_=0;
            const auto commit=budgetFor(current,target,command_pose,available-pending_reserve_,redirect);
            if(!commit.feasible){ROS_WARN("V17_FALLBACK selected transition no longer feasible; no target issued");break;}
            ROS_INFO("CP %d attempt %d goal_reserve=%.2f",target.checkpoint_id,++attempts[target.checkpoint_id],pending_reserve_);
            if (completeCheckpoint(target,command_pose)) {
                remaining.erase(std::remove_if(remaining.begin(), remaining.end(),
                    [&target](const CheckpointTarget& item) { return item.checkpoint_id==target.checkpoint_id; }), remaining.end());
            } else {
                if (!running()) return;
                if(!leg_started_)break;
                retries.failed(target.checkpoint_id,awarded_bands_.size(),positionError(current,target.pose.pose));
                ROS_WARN("CP %d failed after a committed feasible leg; no automatic retry round",target.checkpoint_id);
                // Redirect cost is evaluated from the measured velocity before
                // any subsequent target is accepted.
                if(!pause(.1))return;
            }
        }
        if (!running()) return;
        if(!route_announced_){route_announced_=true;ROS_INFO("V17_INIT_11 ROUTE_READY goal_only=1");}
        pending_reserve_=0;pending_expected_=0;
        bool goal_passed=false;
        // A goal CP can be scored with missing ordinary CPs, but the judge only
        // declares full goal success if every checkpoint has passed.
        for(int attempt=1;running()&&attempt<=2&&!goal_passed;++attempt){
            const auto from=actualPose();
            const auto b=budgetFor(from,goal,goal.pose.pose,mission_deadline_.load()-ros::Time::now().toSec(),redirectTime());
            if(!b.feasible){ROS_WARN("V17_NO_FEASIBLE_GOAL required=%.2f; ending without target churn",b.required);break;}
            if(attempt>1&&positionError(from,goal.pose.pose)>.12)break;
            ROS_INFO("Goal %d attempt %d",goal_id,attempt);
            goal_passed=completeCheckpoint(goal,goal.pose.pose);
        }
        goal_hold_ready_=goal_passed;
        mission_complete_=goal_passed&&remaining.empty();
        ROS_INFO("V17_SCORE_SUMMARY accepted=%zu missing=%zu goal_checkpoint=%d full_completion=%d all_confirmed_level3=%d",
                 awarded_bands_.size(),remaining.size(),goal_passed,static_cast<int>(mission_complete_.load()),all_level3_);
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr&) {
        if (started_.exchange(true) || !running()) return;
        mission_wall_started_=ros::WallTime::now().toSec();
        try {
            mission();
            ROS_INFO("V17 mission callback completed: elapsed=%.2f target=%.1f hard_limit=%.1f",
                     ros::Time::now().toSec()-mission_started_.load(),target_time_,mission_limit_);
            if (!stopped_ && ros::Time::now().toSec() >= mission_deadline_.load()) {
                stopped_ = true;
                cancelActions();
                ROS_ERROR("Global mission deadline reached; further actions cancelled");
            }
        }
        catch (const std::exception& error) {
            stopped_ = true;
            ROS_ERROR_STREAM("Mission failed: " << error.what());
            cancelActions();
        } catch (...) {
            stopped_ = true;
            cancelActions();
            ROS_ERROR("Mission failed with unknown exception");
        }
        mission_done_=true;
    }

    bool stopProcessing(platform_msgs::StopProcessingUserNode::Request&,
                        platform_msgs::StopProcessingUserNode::Response& response) {
        stopped_ = true;
        cancelActions();
        const auto until=ros::WallTime::now()+ros::WallDuration(12.1);
        while (ros::ok() && !emergency_done_ && ros::WallTime::now()<until) ros::WallDuration(0.01).sleep();
        disableWrench();
        response.result = platform_msgs::StopProcessingUserNodeResponse::SUCCESS;
        ROS_INFO("User processing stopped; bounded fresh-feedback braking attempted, physical rest not certified");
        return true;
    }
};

int main(int argc, char** argv) {
    std::setvbuf(stdout,nullptr,_IOLBF,0);
    std::setvbuf(stderr,nullptr,_IONBF,0);
    ros::init(argc, argv, "krpc_user_cpp");
    ros::NodeHandle nh("~");
    try {
        UserTemplate user(nh);
        user.run();
        return 0;
    } catch (const std::exception& error) {
        ros::param::set("/ib2_user/ready", false);
        ROS_FATAL_STREAM("C++ user node failed: " << error.what());
        return 1;
    }
}
