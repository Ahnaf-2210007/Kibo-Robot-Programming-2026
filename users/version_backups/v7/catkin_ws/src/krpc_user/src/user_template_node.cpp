#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <tf/transform_datatypes.h>
#include "../include/wrench_control.h"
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
        start_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
        finish_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
        checkpoints_service_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
        nh_.param("server_timeout", server_timeout_, 15.0);
        nh_.param("service_timeout", service_timeout_, 15.0);
        nh_.param("move_timeout", move_timeout_, 90.0);
        nh_.param("judge_timeout", judge_timeout_, 30.0);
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
            throw std::runtime_error("Invalid V5 goal or scoring margin parameter");
        for (double value : {mission_limit_, finish_margin_, linear_speed_, angular_speed_, edge_overhead_,
                            position_tolerance_, angle_tolerance_, linear_tolerance_, angular_tolerance_,
                            stable_duration_, settle_timeout_})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("V5 parameters must be finite and positive");
        if (finish_margin_ >= mission_limit_ || stable_duration_ > settle_timeout_)
            throw std::runtime_error("Invalid deadline or settling configuration");
        navigation_sub_ = nh_.subscribe("/sensor_fusion/navigation", 1, &UserTemplate::navigationCallback, this);
        for (double value : {server_timeout_, service_timeout_, move_timeout_, judge_timeout_})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Timeout parameters must be finite and positive");
        start_sub_ = nh_.subscribe("/ib2_user/start", 1, &UserTemplate::startCallback, this);
        stop_service_ = nh_.advertiseService("/ib2_user/stop", &UserTemplate::stopProcessing, this);
        ros::param::set("/ib2_user/ready", true);
        ROS_INFO("C++ V7 ready: direct body wrench, target %.1fs, deadline %.1fs", target_time_, mission_limit_);
    }

    void run() {
        ros::AsyncSpinner spinner(2);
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
    double target_time_ = 240.0, mission_started_ = 0.0;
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

    void configureWrench() {
        bool builtin = true;
        ros::param::get("/platform_launch/ctl_only", builtin);
        if (builtin) throw std::runtime_error("V7 requires platform_launch/ctl_only=false to avoid competing wrench publishers");
        nh_.param("wrench_mass", control_config_.mass, 3.216);
        nh_.param("wrench_max_force", control_config_.force, 0.12);
        nh_.param("wrench_max_torque", control_config_.torque, 0.006);
        nh_.param("wrench_max_speed", control_config_.speed, 0.18);
        nh_.param("wrench_max_rate", control_config_.rate, 0.35);
        nh_.param("wrench_braking_acceleration", control_config_.braking, 0.025);
        nh_.param("wrench_angular_braking", control_config_.angular_braking, 0.12);
        nh_.param("wrench_position_gain", control_config_.position_gain, 0.65);
        nh_.param("wrench_velocity_gain", control_config_.velocity_gain, 1.6);
        nh_.param("wrench_attitude_gain", control_config_.attitude_gain, 1.2);
        nh_.param("wrench_rate_gain", control_config_.rate_gain, 0.04);
        control_config_.validate();
        if (!std::isfinite(target_time_) || target_time_ <= 0 || target_time_ > mission_limit_)
            throw std::runtime_error("Invalid target time");
        wrench_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>("/ctl/wrench", 1, false);
    }

    void zeroWrench() {
        geometry_msgs::WrenchStamped msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "body";
        wrench_pub_.publish(msg);
    }

    void disableWrench() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        wrench_active_ = false;
        zeroWrench();
    }

    void setWrenchTarget(const geometry_msgs::Pose& pose) {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (!running()) return;
        target_position_ = tf::Vector3(pose.position.x, pose.position.y, pose.position.z);
        tf::quaternionMsgToTF(pose.orientation, target_attitude_);
        target_attitude_.normalize();
        wrench_active_ = true;
    }

    void controlLoop() {
        double previous_tick = -1.0, last_control_log = -1.0;
        auto last_tick_wall = ros::WallTime::now();
        unsigned last_sequence = 0;
        try {
            while (ros::ok() && !control_exit_) {
                {
                    std::lock_guard<std::mutex> lock(control_mutex_);
                    const double now = ros::Time::now().toSec();
                    if (!wrench_active_) {
                        previous_tick = -1.0;
                        last_tick_wall = ros::WallTime::now();
                    } else if (!running()) {
                        wrench_active_ = false;
                        zeroWrench();
                    } else if (previous_tick >= 0 && now < previous_tick) {
                        throw std::runtime_error("Simulation clock moved backwards during wrench control");
                    } else if (previous_tick < 0 || now-previous_tick >= 0.02) {
                        previous_tick = now;
                        last_tick_wall = ros::WallTime::now();
                        ib2_msgs::Navigation sample;
                        unsigned sequence;
                        if (!navigation(sample, sequence))
                            throw std::runtime_error("Wrench feedback lost or stale");
                        tf::Quaternion q;
                        tf::quaternionMsgToTF(sample.pose.pose.orientation, q);
                        q.normalize();
                        const auto& p = sample.pose.pose.position;
                        const tf::Vector3 position(p.x,p.y,p.z);
                        if (sequence != last_sequence) {
                            const double stamp = sample.pose.header.stamp.isZero() ? now : sample.pose.header.stamp.toSec();
                            controller_.observe(position, q, stamp);
                            last_sequence = sequence;
                        }
                        const auto output = controller_.command(position, q, target_position_, target_attitude_, control_config_);
                        geometry_msgs::WrenchStamped msg;
                        msg.header.stamp = ros::Time::now();
                        msg.header.frame_id = "body";
                        tf::vector3TFToMsg(output.force, msg.wrench.force);
                        tf::vector3TFToMsg(output.torque, msg.wrench.torque);
                        if (wrench_pub_.getNumSubscribers() == 0)
                            throw std::runtime_error("No subscriber to /ctl/wrench");
                        wrench_pub_.publish(msg);
                        if (now-last_control_log >= 1.0) {
                            ROS_INFO("V7 wrench: distance=%.4f angle=%.4f force=%.4f torque=%.5f nav_seq=%u",
                                (target_position_-position).length(),
                                wrench_control::rotationVector(q.inverse()*target_attitude_).length(),
                                output.force.length(), output.torque.length(), sequence);
                            last_control_log=now;
                        }
                    } else if ((ros::WallTime::now()-last_tick_wall).toSec() > 2.0) {
                        throw std::runtime_error("Simulation clock stalled during wrench control");
                    }
                }
                ros::WallDuration(0.002).sleep();
            }
        } catch (const std::exception& e) {
            stopped_ = true;
            disableWrench();
            ROS_ERROR_STREAM("V7 control fault: " << e.what());
        }
        disableWrench();
    }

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
        disableWrench();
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
            if ((ros::WallTime::now() - last_tick).toSec() > 120.0)
                throw std::runtime_error("Simulation clock stalled");
            ros::WallDuration(0.05).sleep();
        }
        return running();
    }

    template<class Service>
    bool call(ros::ServiceClient& client, Service& service) {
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
    bool waitAction(Client& client, double timeout, const char* name, const CheckpointTarget* target = nullptr, bool monitor_motion = false) {
        double last_log = -1.0;
        const auto deadline = ros::Time::now() + ros::Duration(timeout);
        auto last_sim = ros::Time::now();
        auto last_tick = ros::WallTime::now();
        while (running()) {
            if (ros::Time::now() != last_sim) {
                last_sim = ros::Time::now();
                last_tick = ros::WallTime::now();
            }
            if (monitor_motion) stableSample(*target);
            else if (target && ros::Time::now().toSec()-last_log >= 0.5) {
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
        setWrenchTarget(command_pose);
        const double until = ros::Time::now().toSec() + move_timeout_;
        double last_log = -1.0;
        while (running() && ros::Time::now().toSec() < until) {
            if (stableSample(target)) return true;
            if (ros::Time::now().toSec()-last_log >= 1.0) {
                logPose(target, "wrench approach");
                last_log = ros::Time::now().toSec();
            }
            if (!pause(0.02)) return false;
        }
        ROS_WARN("CP %d wrench approach timed out; retaining feedback hold for recovery", target.checkpoint_id);
        return false;
    }

    bool judge(const CheckpointTarget& target) {
        const int id = target.checkpoint_id;
        if (!waitServer(checkpoint_, "/event/checkpoint_passed")) return false;
        krpc_ib2_msgs::CheckpointPassedGoal goal;
        goal.checkpoint_id = id;
        {
            std::lock_guard<std::mutex> lock(action_mutex_);
            if (!running()) return false;
            judging_ = true;
            checkpoint_.sendGoal(goal);
        }
        const bool done = waitAction(checkpoint_, judge_timeout_, "Checkpoint judgement", &target);
        std::lock_guard<std::mutex> lock(action_mutex_);
        judging_ = false;
        const auto result = checkpoint_.getResult();
        if (result) ROS_INFO_STREAM("Checkpoint " << id << ": " << result->message);
        if (!result) ROS_ERROR("Checkpoint judgement returned no result");
        return running() && done && result && result->success;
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

    double travelEstimate(const geometry_msgs::Pose& a, const geometry_msgs::Pose& b) const {
        return std::max(wrench_control::motionTime(positionError(a,b), control_config_.speed, control_config_.braking),
                        wrench_control::motionTime(angleError(a,b), control_config_.rate, control_config_.angular_braking))
                        + edge_overhead_ + stable_duration_ + 1.0;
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

    bool stableSample(const CheckpointTarget& target) {
        const double position_limit = std::min(target.radius * band_margin_,
            target.is_goal ? goal_position_tolerance_ : position_tolerance_);
        const double stable_required = target.is_goal ? goal_stable_duration_ : stable_duration_;
        ib2_msgs::Navigation sample;
        unsigned sequence;
        if (!navigation(sample, sequence)) stability_.since = -1.0;
        else if (sequence != stability_.sequence) {
            stability_.sequence = sequence;
            const double now = ros::Time::now().toSec();
            if (stability_.last < 0 || now-stability_.last > 0.25 || now < stability_.last) stability_.since = -1.0;
            stability_.last = now;
            const auto scoring = scoringAngles(sample.pose.pose,target);
            const double position = positionError(sample.pose.pose, target.pose.pose);
            const double angle = angleError(sample.pose.pose, target.pose.pose);
            const bool stable = position <= position_limit && angle <= angle_tolerance_ &&
                scoring.centering <= target.centering_limit * band_margin_ &&
                scoring.roll <= target.roll_limit * band_margin_ &&
                magnitude(sample.twist.linear) <= linear_tolerance_ &&
                magnitude(sample.twist.angular) <= angular_tolerance_;
            if (!stable) stability_.since = -1.0;
            else if (stability_.since < 0.0) stability_.since = ros::Time::now().toSec();
            else if (now-stability_.since >= stable_required) return true;
        }
        return false;
    }

    bool settle(const CheckpointTarget& target) {
        const auto deadline = ros::Time::now() + ros::Duration(settle_timeout_);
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
        const auto started = ros::Time::now();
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
        return passed;
    }

    void mission() {
        // Start the deadline before the service call, conservatively including its latency.
        mission_started_ = ros::Time::now().toSec();
        mission_deadline_ = mission_started_ + mission_limit_ - finish_margin_;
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
            std::vector<CheckpointTarget> candidates;
            for (const auto& target : remaining)
                if (!deferred.count(target.checkpoint_id) && attempts[target.checkpoint_id] < 3)
                    candidates.push_back(target);
            if (candidates.empty()) {
                deferred.clear();
                for (const auto& target : remaining)
                    if (attempts[target.checkpoint_id] < 3) candidates.push_back(target);
                if (candidates.empty()) throw std::runtime_error("Checkpoint retries exhausted; mission incomplete");
            }
            const auto current = actualPose();
            ROS_INFO("Planning pose xyz=(%.4f,%.4f,%.4f) quaternion=(%.4f,%.4f,%.4f,%.4f)",
                     current.position.x,current.position.y,current.position.z,current.orientation.x,
                     current.orientation.y,current.orientation.z,current.orientation.w);
            std::vector<geometry_msgs::Pose> poses;
            std::vector<int> groups;
            for (size_t i=0; i<candidates.size(); ++i) {
                const auto& cp=candidates[i];
                poses.push_back(cp.pose.pose);
                groups.push_back(i);
                // Recover at the nominal target. Bound DP memory on large layouts.
                if (attempts[cp.checkpoint_id] || candidates.size()>11) continue;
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
                    if (angles.centering>cp.centering_limit*band_margin_*0.5 ||
                        angles.roll>cp.roll_limit*band_margin_*0.5 ||
                        positionError(pose,cp.pose.pose)>cp.radius*band_margin_*0.5 ||
                        angleError(pose,cp.pose.pose)>angle_tolerance_*0.5) continue;
                    poses.push_back(pose);
                    groups.push_back(i);
                }
            }
            const int start_index=poses.size();
            poses.push_back(current);
            poses.push_back(goal.pose.pose);
            std::vector<std::vector<double>> cost(poses.size(), std::vector<double>(poses.size()));
            for (size_t i=0; i<poses.size(); ++i)
                for (size_t j=0; j<poses.size(); ++j) cost[i][j]=travelEstimate(poses[i],poses[j]);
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
            const double available = mission_deadline_.load()-ros::Time::now().toSec();
            const double target_remaining = mission_started_ + target_time_ - ros::Time::now().toSec();
            ROS_INFO("V7 budget target_remaining=%.2f hard_work_remaining=%.2f estimate=%.2f pending=%zu",
                     target_remaining, available, estimate, remaining.size());
            if (estimate > target_remaining)
                ROS_WARN("240s target at risk: continuing within unchanged control limits and hard deadline");
            const double goal_reserve = travelEstimate(target.pose.pose, goal.pose.pose) + 2.0;
            if (attempts[target.checkpoint_id] > 0 &&
                available < travelEstimate(current,target.pose.pose) + goal_reserve)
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
        bool goal_passed = false;
        for (int attempt=1; running() && attempt<=3 && !goal_passed; ++attempt) {
            ROS_INFO("Goal %d attempt %d/3", goal_id, attempt);
            goal_passed = completeCheckpoint(goal,goal.pose.pose);
            if (!goal_passed && !pause(1.0)) return;
        }
        if (!goal_passed) throw std::runtime_error("Goal checkpoint was not confirmed");
        krpc_ib2_msgs::MissionFinished finish_request;
        if (running() && !call(finish_service_, finish_request)) ROS_ERROR("Mission finish was not acknowledged");
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr&) {
        if (started_.exchange(true) || !running()) return;
        try {
            mission();
            ROS_INFO("V7 mission callback completed: elapsed=%.2f target=%.1f hard_limit=%.1f",
                     ros::Time::now().toSec()-mission_started_,target_time_,mission_limit_);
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
        stopped_ = true;
        cancelActions();
        response.result = platform_msgs::StopProcessingUserNodeResponse::SUCCESS;
        ROS_INFO("User processing stopped and wrench zeroed; zero wrench does not certify physical rest");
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
