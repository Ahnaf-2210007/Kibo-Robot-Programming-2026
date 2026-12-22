// ROS and mission interfaces used by the user node.
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <tf/transform_datatypes.h>
#include "../include/wrench_control.h"
#include "../include/flight_envelope.h"
#include <regex>
#include <iomanip>
#include <limits>
#include <ib2_msgs/Navigation.h>
#include "../include/pose_route.h"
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

// Information for one checkpoint, including its position and scoring limits.
struct CheckpointTarget {
    int checkpoint_id;
    geometry_msgs::PoseStamped pose;
    judge_geometry::Vector marker;
    double radius, centering_limit, roll_limit;
    bool is_goal = false;
};

class UserTemplate {
public:
    // Set up ROS services, subscriptions, parameters, and the wrench controller.
    explicit UserTemplate(ros::NodeHandle& nh) : nh_(nh),
        checkpoint_("/event/checkpoint_passed", true) {
        start_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
        finish_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
        checkpoints_service_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
        nh_.param("server_timeout", server_timeout_, 15.0);
        nh_.param("service_timeout", service_timeout_, 15.0);
        nh_.param("move_timeout", move_timeout_, 60.0);
        nh_.param("judge_timeout", judge_timeout_, 8.0);
        nh_.param("mission_time_limit", mission_limit_, 300.0);
        nh_.param("finish_margin", finish_margin_, 2.0);
        nh_.param("linear_speed_estimate", linear_speed_, 0.10);
        nh_.param("angular_speed_estimate", angular_speed_, 0.15);
        nh_.param("edge_overhead", edge_overhead_, 2.0);
        nh_.param("mission_target_time", target_time_, 240.0);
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
        for (double value : {server_timeout_, service_timeout_, move_timeout_, judge_timeout_})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Timeout parameters must be finite and positive");
        start_sub_ = nh_.subscribe("/ib2_user/start", 1, &UserTemplate::startCallback, this);
        stop_service_ = nh_.advertiseService("/ib2_user/stop", &UserTemplate::stopProcessing, this);
        ros::param::set("/ib2_user/ready", true);
        ROS_INFO("C++ V8 ready: direct body wrench, target %.1fs, deadline %.1fs", target_time_, mission_limit_);
    }

    void run() {
        // Run ROS callbacks and wrench control in separate threads.
        ros::AsyncSpinner spinner(3);
        spinner.start();
        control_thread_ = std::thread(&UserTemplate::controlLoop, this);
        ros::waitForShutdown();
        stopped_ = true;
        cancelActions();
        control_exit_ = true;
        if (control_thread_.joinable()) control_thread_.join();
        spinner.stop();
    }

private:
    // ROS communication clients and the shared mission state.
    ros::NodeHandle nh_;
    ros::Subscriber start_sub_;
    ros::ServiceServer stop_service_;
    actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_;
    ros::ServiceClient start_service_, finish_service_, checkpoints_service_;
    std::atomic<bool> started_{false}, stopped_{false};
    std::mutex action_mutex_;
    bool judging_ = false;
    double server_timeout_, service_timeout_, move_timeout_, judge_timeout_;
    double mission_limit_, finish_margin_, linear_speed_, angular_speed_, edge_overhead_;
    double position_tolerance_, angle_tolerance_, linear_tolerance_, angular_tolerance_;
    double stable_duration_, settle_timeout_;
    double goal_position_tolerance_, goal_stable_duration_, band_margin_;
    std::atomic<double> mission_deadline_{0.0};
    double target_time_ = 240.0;
    std::atomic<double> mission_started_{0.0};
    double route_overlap_=0.85, route_scale_[3]={1.345,1.345,1.345};
    double pending_reserve_=0.0, leg_deadline_=0.0;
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
        // Load controller and safety settings, then reject unsafe configurations.
        bool builtin=true;
        ros::param::get("/platform_launch/ctl_only",builtin);
        if (builtin) throw std::runtime_error("V8 requires platform_launch/ctl_only=false");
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
        nh_.param("wrench_braking_delay",control_config_.delay,0.30);
        nh_.param("wrench_stopping_margin",control_config_.stop_margin,0.04);
        nh_.param("wrench_approach_speed",control_config_.approach_speed,0.06);
        nh_.param("wrench_approach_radius",control_config_.approach_radius,0.30);
        nh_.param("route_overlap",route_overlap_,0.85);
        double scale=1.345;
        nh_.param("route_initial_scale",scale,1.345);
        nh_.param("enable_pose_offsets",enable_pose_offsets_,false);
        nh_.param("boundary_verified",envelope_.enabled,false);
        nh_.param("boundary_clearance",envelope_.clearance,0.12);
        if (!std::isfinite(scale) || scale<1 || scale>3 || !std::isfinite(route_overlap_) || route_overlap_<0 || route_overlap_>1)
            throw std::runtime_error("Invalid route calibration parameters");
        for (double& value:route_scale_) value=scale;
        control_config_.validate();
        // Preserve the successful V7 caps in the default V8 implementation.
        if (control_config_.force>0.12 || control_config_.torque>0.006 || control_config_.speed>0.18 || control_config_.rate>0.35)
            throw std::runtime_error("V8 caps must not exceed the V7 baseline");
        if (!std::isfinite(target_time_) || target_time_<=0 || target_time_>mission_limit_)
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
        } else ROS_WARN("V8 boundary map not supplied: physical boundary/obstacle protection is inactive");
        wrench_pub_=nh_.advertise<geometry_msgs::WrenchStamped>("/ctl/wrench",1,false);
    }

    void zeroWrench() {
        // Publish a zero wrench command to stop sending new force or torque.
        geometry_msgs::WrenchStamped msg;
        msg.header.stamp=ros::Time::now(); msg.header.frame_id="body";
        wrench_pub_.publish(msg);
    }
    void disableWrench() {
        // Turn off control and immediately publish a zero wrench command.
        std::lock_guard<std::mutex> lock(control_mutex_);
        wrench_active_=false; emergency_=false; emergency_done_=true;
        zeroWrench();
    }
    void beginEmergencyUnlocked() {
        // Start a timed braking stop while fresh navigation remains available.
        if (emergency_) return;
        emergency_=true; emergency_done_=false;
        const double now=ros::Time::now().toSec();
        const double hard=mission_started_.load()>0 ? mission_started_.load()+mission_limit_ : now+3;
        const double braking_time=std::min(8.0,std::max(2.0,std::max(controller_.velocity().length()/control_config_.braking,controller_.angularVelocity().length()/control_config_.angular_braking)+control_config_.delay));
        emergency_sim_end_=std::min(now+braking_time,hard);
        emergency_wall_end_=ros::WallTime::now().toSec()+12.0;
        ROS_WARN("V8 controlled stop requested; braking only while fresh feedback is available");
    }
    void requestEmergency() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (wrench_active_) beginEmergencyUnlocked();
        else { emergency_done_=true; zeroWrench(); }
    }
    void setWrenchTarget(const geometry_msgs::Pose& pose, const CheckpointTarget* cp=nullptr) {
        // Replace the controller target with a validated position and attitude.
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
        // Brake and wait until the estimated linear and angular speeds are low.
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
        // Record the current pose, estimated motion, and wrench command as JSON.
        std::ostringstream log;
        log<<std::fixed<<std::setprecision(6);
        log<<"V8_TELEMETRY {\"simulation_time\":"<<ros::Time::now().toSec()
           <<",\"checkpoint_id\":"<<(control_has_target_?control_target_.checkpoint_id:-1)
           <<",\"control_mode\":\""<<wrench_control::modeName(out.mode)<<"\""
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
           <<",\"navigation_age\":"<<age<<",\"navigation_ready\":"<<(navigation_ready_?"true":"false")
           <<",\"boundary_brake\":"<<(boundary_brake?"true":"false");
        if (control_has_target_) {
            const auto angles=scoringAngles(sample.pose.pose,control_target_);
            log<<",\"position_error\":"<<positionError(sample.pose.pose,control_target_.pose.pose)
               <<",\"centering_error\":"<<angles.centering<<",\"roll_error\":"<<angles.roll
               <<",\"projected_roll_error\":"<<angles.projected_roll<<",\"roll_conditioning\":"<<angles.conditioning;
        }
        log<<"}";
        ROS_INFO_STREAM(log.str());
    }

    void controlLoop() {
        // Run the wrench controller periodically using fresh navigation samples.
        double previous_tick=-1,last_log=-1,missing_since=-1,recovery_since=-1,invalid_since=-1;
        auto last_tick_wall=ros::WallTime::now();
        auto missing_wall=ros::WallTime::now();
        unsigned last_sequence=0;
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
                        if (!running()) beginEmergencyUnlocked();
                        if (emergency_ && (now>=emergency_sim_end_ || ros::WallTime::now().toSec()>=emergency_wall_end_)) {
                            wrench_active_=false; emergency_done_=true; zeroWrench();
                            ROS_WARN("V8 controlled-stop window ended; physical rest not guaranteed");
                        } else if (previous_tick>=0 && now<previous_tick) {
                            throw std::runtime_error("Simulation clock moved backwards");
                        } else if (previous_tick<0 || now-previous_tick>=0.02) {
                            previous_tick=now; last_tick_wall=ros::WallTime::now();
                            ib2_msgs::Navigation sample; unsigned sequence;
                            if (!navigation(sample,sequence)) {
                                navigation_ready_=false; recovering=true; recovery_since=-1;
                                zeroWrench();
                                if (missing_since<0) {
                                    missing_since=now; missing_wall=ros::WallTime::now();
                                    ROS_WARN("V8 feedback degraded: zero command while waiting for fresh navigation");
                                }
                                if (emergency_) { wrench_active_=false; emergency_done_=true; }
                                else if (now-missing_since>1.0 || (ros::WallTime::now()-missing_wall).toSec()>4.0)
                                    throw std::runtime_error("Sustained navigation loss; no verified blind-stop mechanism");
                            } else {
                                if (envelope_.enabled && sample.pose.header.frame_id!=boundary_frame_)
                                    throw std::runtime_error("Navigation frame does not match verified boundary frame");
                                if (missing_since>=0) { controller_reseed_=true; missing_since=-1; }
                                tf::Quaternion q; tf::quaternionMsgToTF(sample.pose.pose.orientation,q); q.normalize();
                                const auto position=point(sample.pose.pose);
                                if (sequence!=last_sequence) {
                                    const double stamp=sample.pose.header.stamp.isZero()?now:sample.pose.header.stamp.toSec();
                                    const bool valid=controller_.observe(position,q,stamp);
                                    last_sequence=sequence;
                                    if (!valid) {
                                        recovering=true; recovery_since=-1;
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
                                        ROS_INFO("V8 navigation recovered; resuming bounded control");
                                    }
                                }
                                navigation_ready_=!recovering;
                                const auto velocity=controller_.velocity();
                                const double speed=velocity.length();
                                const auto projected=position+(speed>1e-6 ? velocity*(wrench_control::stoppingDistance(speed,control_config_)/speed) : tf::Vector3(0,0,0));
                                const bool boundary_brake=!envelope_.segmentFree(position,projected);
                                if (!envelope_.inside(position)) {
                                    stopped_=true; beginEmergencyUnlocked();
                                    ROS_ERROR_THROTTLE(1.0,"Measured pose outside verified region: braking with fresh feedback");
                                }
                                const auto out=controller_.command(position,q,target_position_,target_attitude_,control_config_,
                                    judgment_hold_,recovering || forced_recovery_ || boundary_brake,emergency_);
                                if (!wrench_pub_.getNumSubscribers()) throw std::runtime_error("Wrench subscriber disconnected");
                                geometry_msgs::WrenchStamped msg;
                                msg.header.stamp=ros::Time::now(); msg.header.frame_id="body";
                                tf::vector3TFToMsg(out.force,msg.wrench.force); tf::vector3TFToMsg(out.torque,msg.wrench.torque);
                                wrench_pub_.publish(msg);
                                if (now-last_log>=0.25 || out.mode!=previous_mode) {
                                    const double age=sample.pose.header.stamp.isZero()?0:(ros::Time::now()-sample.pose.header.stamp).toSec();
                                    logControl(sample,q,out,age,boundary_brake); last_log=now; previous_mode=out.mode;
                                }
                                if (emergency_ && controller_.ready() && speed<0.015 && controller_.angularVelocity().length()<0.025) {
                                    emergency_done_=true; wrench_active_=false; zeroWrench();
                                    ROS_INFO("V8 controlled stop reached measured low velocities");
                                }
                            }
                        } else if ((ros::WallTime::now()-last_tick_wall).toSec()>2.0) {
                            throw std::runtime_error("Simulation clock stalled during wrench control");
                        }
                    }
                }
                ros::WallDuration(0.002).sleep();
            }
        } catch (const std::exception& e) {
            stopped_=true; navigation_ready_=false;
            ROS_ERROR_STREAM("V8 control fault: "<<e.what());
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
        // Return false after a stop or after the configured mission deadline.
        const double deadline = mission_deadline_.load();
        return ros::ok() && !stopped_ && (deadline == 0.0 || ros::Time::now().toSec() < deadline);
    }

    void cancelActions() {
        std::lock_guard<std::mutex> lock(action_mutex_);
        if (judging_) checkpoint_.cancelGoal();
        requestEmergency();
    }

    bool pause(double seconds) {
        // Wait briefly while checking for mission stops and stalled simulation time.
        const auto end = ros::Time::now() + ros::Duration(seconds);
        auto previous = ros::Time::now();
        auto last_tick = ros::WallTime::now();
        while (running() && ros::Time::now() < end) {
            if (ros::Time::now() != previous) {
                previous = ros::Time::now();
                last_tick = ros::WallTime::now();
            }
            if ((ros::WallTime::now() - last_tick).toSec() > 120.0)
                throw std::runtime_error("Simulation clock stalled");
            ros::WallDuration(0.01).sleep();
        }
        return running();
    }

    template<class Service>
    bool call(ros::ServiceClient& client, Service& service) {
        // Call a ROS service without blocking the mission callback indefinitely.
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
        ROS_INFO_STREAM(client.getService() << ": success=" << service.response.success
                        << " message=" << service.response.message);
        return running() && service.response.success;
    }

    static std::vector<double> array(const boost::property_tree::ptree& tree) {
        // Read a JSON numeric array and reject invalid checkpoint data.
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
        // Download checkpoint JSON and convert it into target structures.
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
        // Wait for an action result while keeping checkpoint pose correction active.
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
                (ros::WallTime::now() - last_tick).toSec() > 120.0) {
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
        // Approach the target while checking that the path is collision-free.
        const auto initial=actualPose();
        if (!envelope_.segmentFree(point(initial),point(command_pose)))
            throw std::runtime_error("Selected transition is not collision-free in the configured envelope");
        setWrenchTarget(command_pose,&target);
        const double until=std::min(leg_deadline_-2.0,ros::Time::now().toSec()+move_timeout_);
        double last_log=-1,best=std::numeric_limits<double>::infinity(),progress=ros::Time::now().toSec();
        while (running() && ros::Time::now().toSec()<until) {
            if (stableSample(target)) return true;
            if (ros::Time::now().toSec()-last_log>=0.5) {
                logPose(target,"wrench approach"); last_log=ros::Time::now().toSec();
                ib2_msgs::Navigation sample; unsigned seq;
                if (navigation(sample,seq)) {
                    const double error=positionError(sample.pose.pose,target.pose.pose)+0.15*angleError(sample.pose.pose,target.pose.pose);
                    if (error<best-0.01) { best=error; progress=last_log; }
                    if (last_log-progress>12.0) {
                        ROS_WARN("CP %d no meaningful approach progress for 12s",target.checkpoint_id);
                        break;
                    }
                }
            }
            if (!pause(0.02)) return false;
        }
        ROS_WARN("CP %d approach budget exhausted: braking before replanning",target.checkpoint_id);
        if (!brakeAndWait(std::min(3.0,std::max(0.0,leg_deadline_-ros::Time::now().toSec())))) {
            stopped_=true; requestEmergency();
        }
        return false;
    }

    bool judgment_breached_=false;
    bool judge(const CheckpointTarget& target) {
        // Ask the judge to score a checkpoint and record the awarded band.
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
        const bool done=waitAction(checkpoint_,std::min(judge_timeout_,std::max(0.0,leg_deadline_-ros::Time::now().toSec())),"Checkpoint judgement",&target);
        std::lock_guard<std::mutex> lock(action_mutex_);
        judging_=false;
        const auto result=checkpoint_.getResult();
        if (!done || !result) {
            stopped_=true; requestEmergency();
            ROS_ERROR("Judgment outcome unavailable; refusing an ambiguous retry");
            return false;
        }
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
        ROS_INFO("V8_AWARD checkpoint=%d band=%d margin_breached=%d",id,band,judgment_breached_);
        return true;
    }

    void navigationCallback(const ib2_msgs::Navigation::ConstPtr& message) {
        // Store only a new navigation sample and update its sequence number.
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
        // Return a fresh, finite navigation sample or mark feedback unavailable.
        std::lock_guard<std::mutex> lock(navigation_mutex_);
        if (navigation_received_.isZero() ||
            (ros::WallTime::now()-navigation_received_).toSec() > 2.0 ||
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

    double baseTravel(const geometry_msgs::Pose& a,const geometry_msgs::Pose& b,int* kind=nullptr) const {
        const double tp=wrench_control::motionTime(positionError(a,b),control_config_.speed,control_config_.braking);
        const double tq=wrench_control::motionTime(angleError(a,b),control_config_.rate,control_config_.angular_braking);
        if (kind) *kind=tp>2*tq ? 0 : (tq>2*tp ? 1 : 2);
        return tp+tq-route_overlap_*std::min(tp,tq);
    }
    double travelEstimate(const geometry_msgs::Pose& a,const geometry_msgs::Pose& b) const {
        // Estimate motion time, including position and settling overhead.
        if (!envelope_.segmentFree(point(a),point(b))) return std::numeric_limits<double>::infinity();
        int kind=0;
        const double raw=baseTravel(a,b,&kind);
        return route_scale_[kind]*raw+edge_overhead_+stable_duration_+1.0;
    }
    void calibrateTravel(const geometry_msgs::Pose& from,const geometry_msgs::Pose& to,double elapsed) {
        // Adjust route timing estimates using the measured previous leg duration.
        int kind=0; const double base=baseTravel(from,to,&kind);
        if (base<2 || !std::isfinite(elapsed)) return;
        const double observed=std::max(1.0,std::min(2.5,(elapsed-edge_overhead_-stable_duration_-1.0)/base));
        const double old=route_scale_[kind];
        route_scale_[kind]=std::max(old-0.05,0.8*old+0.2*observed);
        ROS_INFO("V8_CALIBRATION class=%d measured=%.3f base=%.3f scale_before=%.3f scale_after=%.3f",kind,elapsed,base,old,route_scale_[kind]);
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

    bool poseQualifies(const ib2_msgs::Navigation& sample,const CheckpointTarget& target) {
        // Check position, attitude, centering, roll, and velocity tolerances.
        const double position_limit=std::min(target.radius*band_margin_,target.is_goal?goal_position_tolerance_:position_tolerance_);
        const auto scoring=scoringAngles(sample.pose.pose,target);
        const double angle=angleError(sample.pose.pose,target.pose.pose);
        const bool conditioned=scoring.conditioning>=1e-3 ||
            (angle<=0.025 && scoring.projected_roll<=std::min(2.0,target.roll_limit*band_margin_));
        return conditioned && positionError(sample.pose.pose,target.pose.pose)<=position_limit && angle<=angle_tolerance_ &&
            scoring.centering<=target.centering_limit*band_margin_ && scoring.roll<=target.roll_limit*band_margin_ &&
            magnitude(sample.twist.linear)<=linear_tolerance_ && magnitude(sample.twist.angular)<=angular_tolerance_;
    }

    bool stableSample(const CheckpointTarget& target) {
        // Require the same valid checkpoint pose to remain stable for a duration.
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
            if (!stable) stability_.since = -1.0;
            else if (stability_.since < 0.0) stability_.since = ros::Time::now().toSec();
            else if (now-stability_.since >= stable_required) return true;
        }
        return false;
    }

    bool settle(const CheckpointTarget& target) {
        const auto deadline = ros::Time(std::min(leg_deadline_,ros::Time::now().toSec()+settle_timeout_));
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

    bool completeCheckpoint(const CheckpointTarget& target, const geometry_msgs::Pose& command_pose) {
        // Move to a checkpoint, allow it to settle, and request judgment.
        const auto started = ros::Time::now();
        const auto initial=actualPose();
        const double predicted=travelEstimate(initial,command_pose);
        const double available=mission_deadline_.load()-started.toSec()-pending_reserve_;
        const double budget=std::min(available,std::min(move_timeout_+judge_timeout_,std::max(15.0,1.6*predicted+4.0)));
        if (!std::isfinite(predicted) || budget<5.0)
            throw std::runtime_error("Insufficient estimated budget or infeasible transition");
        leg_deadline_=started.toSec()+budget;
        ROS_INFO("V8_LEG checkpoint=%d predicted=%.3f budget=%.3f remaining_route_reserve=%.3f",target.checkpoint_id,predicted,budget,pending_reserve_);
        stability_ = StabilityWindow{};
        if (!move(target, command_pose)) return false;
        const auto stable = ros::Time::now();
        bool passed = judge(target);
        if (!passed) stability_ = StabilityWindow{};
        if (!passed && running() && pause(0.5) && settle(target)) passed = judge(target);
        ROS_INFO("CP %d simulation seconds: motion_and_settling=%.3f judgment_and_retry=%.3f",
                 target.checkpoint_id,(stable-started).toSec(),(ros::Time::now()-stable).toSec());
        ROS_INFO("CP %d passed=%d elapsed=%.2f remaining=%.2f", target.checkpoint_id, passed,
                 (ros::Time::now()-started).toSec(), mission_deadline_.load()-ros::Time::now().toSec());
        if (passed) calibrateTravel(initial,command_pose,(ros::Time::now()-started).toSec());
        return passed;
    }

    void mission() {
        // Plan checkpoints, perform them in an efficient order, then finish the goal.
        // Start the deadline before the service call, conservatively including its latency.
        mission_started_ = ros::Time::now().toSec();
        mission_deadline_ = mission_started_.load() + mission_limit_ - finish_margin_;
        const auto connection_deadline=ros::WallTime::now()+ros::WallDuration(server_timeout_);
        while (running() && wrench_pub_.getNumSubscribers()==0 && ros::WallTime::now()<connection_deadline)
            ros::WallDuration(0.02).sleep();
        if (!running() || wrench_pub_.getNumSubscribers()==0)
            throw std::runtime_error("Wrench subscriber did not connect");
        setWrenchTarget(actualPose());
        krpc_ib2_msgs::MissionStart start_request;
        if (!call(start_service_, start_request)) return;
        int goal_id = -1;
        const auto targets = resolve(goal_id);
        CheckpointTarget goal;
        std::vector<CheckpointTarget> remaining;
        for (const auto& target : targets) {
            if (target.checkpoint_id == goal_id) goal = target;
            else remaining.push_back(target);
        }
        if (targets.empty()) throw std::runtime_error("No usable checkpoints");
        std::set<int> deferred;
        std::map<int,int> attempts;
        while (running() && !remaining.empty()) {
            std::vector<CheckpointTarget> candidates=remaining;
            for (const auto& target:candidates)
                if (attempts[target.checkpoint_id]>=3)
                    throw std::runtime_error("Checkpoint retries exhausted; mission incomplete");
            const auto current = actualPose();
            ROS_INFO("Planning pose xyz=(%.4f,%.4f,%.4f) quaternion=(%.4f,%.4f,%.4f,%.4f)",
                     current.position.x,current.position.y,current.position.z,current.orientation.x,
                     current.orientation.y,current.orientation.z,current.orientation.w);
            std::vector<geometry_msgs::Pose> poses;
            std::vector<int> groups;
            // Add small, validated candidate poses only for the nominal checkpoint layout.
            for (size_t i=0; i<candidates.size(); ++i) {
                const auto& cp=candidates[i];
                poses.push_back(cp.pose.pose);
                groups.push_back(i);
                // Recover at the nominal target. Bound DP memory on large layouts.
                if (!enable_pose_offsets_ || attempts[cp.checkpoint_id] || candidates.size()>11) continue;
                for (int direction : {-1,0,1}) for (int roll : {-1,0,1}) {
                    if (!direction && !roll) continue;
                    auto pose=cp.pose.pose;
                    // Move at most 1.5 cm along the station's longitudinal axis.
                    pose.position.x += direction*std::min(0.015,position_tolerance_*0.4);
                    // Compose nominal attitude with a small camera-axis rotation.
                    const double half=roll*std::acos(-1.0)/180.0;
                    const auto q=pose.orientation;
                    const double c=std::cos(half), h=std::sin(half);
                    pose.orientation.x=q.x*c+q.w*h;
                    pose.orientation.y=q.y*c+q.z*h;
                    pose.orientation.z=q.z*c-q.y*h;
                    pose.orientation.w=q.w*c-q.x*h;
                    const auto angles=scoringAngles(pose,cp);
                    if (angles.centering>cp.centering_limit*band_margin_-3.0 ||
                        angles.roll>cp.roll_limit*band_margin_-3.0 ||
                        positionError(pose,cp.pose.pose)>std::min(cp.radius*band_margin_,position_tolerance_)-0.03 ||
                        angleError(pose,cp.pose.pose)>angle_tolerance_*0.5) continue;
                    poses.push_back(pose);
                    groups.push_back(i);
                }
            }
            const int start_index=poses.size();
            poses.push_back(current);
            poses.push_back(goal.pose.pose);
            // Build a route cost matrix from the current pose through all checkpoints to the goal.
            std::vector<std::vector<double>> cost(poses.size(), std::vector<double>(poses.size()));
            for (size_t i=0; i<poses.size(); ++i)
                for (size_t j=0; j<poses.size(); ++j) {
                    cost[i][j]=travelEstimate(poses[i],poses[j]);
                    if (j==poses.size()-1) cost[i][j]+=goal_stable_duration_-stable_duration_;
                    if (i==static_cast<size_t>(start_index) && j<groups.size() && deferred.count(candidates[groups[j]].checkpoint_id))
                        cost[i][j]+=8.0;
                }
            const auto order=bestPoseRoute(groups,candidates.size(),cost);
            std::ostringstream route;
            double estimate=0;
            int previous=start_index;
            for (int index : order) {
                route << candidates[groups[index]].checkpoint_id << " ";
                estimate+=cost[previous][index];
                previous=index;
            }
            estimate+=cost[previous].back();
            ROS_INFO_STREAM("Minimum estimated route: " << route.str() << "goal=" << goal_id << " seconds=" << estimate);
            const auto target=candidates[groups[order.front()]];
            const auto command_pose=poses[order.front()];
            pending_reserve_=estimate-cost[start_index][order.front()];
            const double available = mission_deadline_.load()-ros::Time::now().toSec();
            const double target_remaining = mission_started_.load() + target_time_ - ros::Time::now().toSec();
            ROS_INFO("V8 budget target_remaining=%.2f hard_work_remaining=%.2f estimate=%.2f pending=%zu",
                     target_remaining, available, estimate, remaining.size());
            if (estimate > target_remaining)
                ROS_WARN("240s target at risk: continuing within unchanged control limits and hard deadline");
            const double goal_reserve = travelEstimate(target.pose.pose, goal.pose.pose) + 2.0;
            if (attempts[target.checkpoint_id] > 0 &&
                available < travelEstimate(current,target.pose.pose) + pending_reserve_)
                throw std::runtime_error("Insufficient estimated time for recovery and goal");
            ROS_INFO("CP %d attempt %d/3 goal_reserve=%.2f", target.checkpoint_id,
                     ++attempts[target.checkpoint_id], goal_reserve);
            if (completeCheckpoint(target,command_pose)) {
                remaining.erase(std::remove_if(remaining.begin(), remaining.end(),
                    [&target](const CheckpointTarget& item) { return item.checkpoint_id==target.checkpoint_id; }), remaining.end());
            } else {
                if (!running()) return;
                deferred.insert(target.checkpoint_id);
                ROS_WARN("CP %d deferred; replanning from measured pose", target.checkpoint_id);
                if (!pause(1.0)) return;
            }
        }
        if (!running() || !remaining.empty()) return;
        pending_reserve_=0;
        bool goal_passed = false;
        for (int attempt=1; running() && attempt<=3 && !goal_passed; ++attempt) {
            ROS_INFO("Goal %d attempt %d/3", goal_id, attempt);
            goal_passed = completeCheckpoint(goal,goal.pose.pose);
            if (!goal_passed && !pause(1.0)) return;
        }
        if (!goal_passed) throw std::runtime_error("Goal checkpoint was not confirmed");
        ROS_INFO("V8_SCORE_SUMMARY accepted=%zu all_confirmed_level3=%d",awarded_bands_.size(),all_level3_);
        krpc_ib2_msgs::MissionFinished finish_request;
        if (running() && !call(finish_service_, finish_request)) ROS_ERROR("Mission finish was not acknowledged");
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr&) {
        // Start the mission once, and stop safely if its callback reports a failure.
        if (started_.exchange(true) || !running()) return;
        try {
            mission();
            ROS_INFO("V8 mission callback completed: elapsed=%.2f target=%.1f hard_limit=%.1f",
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
    }

    bool stopProcessing(platform_msgs::StopProcessingUserNode::Request&,
                        platform_msgs::StopProcessingUserNode::Response& response) {
        // Respond to an external stop request after attempting bounded braking.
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
