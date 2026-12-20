#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <ib2_msgs/CtlCommandAction.h>
#include <ib2_msgs/CtlStatusType.h>
#include <ib2_msgs/CtlStatus.h>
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
#include <chrono>
#include <sstream>
#include <stdexcept>
#include <vector>

struct CheckpointTarget {
    int checkpoint_id;
    geometry_msgs::PoseStamped pose;
};

class UserTemplate {
public:
    explicit UserTemplate(ros::NodeHandle& nh) : nh_(nh),
        command_("/ctl/command", true), checkpoint_("/event/checkpoint_passed", true) {
        start_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
        finish_service_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
        checkpoints_service_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
        nh_.param("server_timeout", server_timeout_, 15.0);
        nh_.param("service_timeout", service_timeout_, 15.0);
        nh_.param("move_timeout", move_timeout_, 90.0);
        nh_.param("judge_timeout", judge_timeout_, 30.0);
        nh_.param("route_time_limit", route_time_limit_, 270.0);
        for (double value : {server_timeout_, service_timeout_, move_timeout_, judge_timeout_, route_time_limit_})
            if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Timeout parameters must be finite and positive");
        status_sub_ = nh_.subscribe("/ctl/status", 1, &UserTemplate::statusCallback, this);
        start_sub_ = nh_.subscribe("/ib2_user/start", 1, &UserTemplate::startCallback, this);
        stop_service_ = nh_.advertiseService("/ib2_user/stop", &UserTemplate::stopProcessing, this);
        ros::param::set("/ib2_user/ready", true);
        ROS_INFO("C++ V3 ready: bounded movement retries, nearest-first checkpoints, then goal");
    }

    void run() {
        ros::AsyncSpinner spinner(2);
        spinner.start();
        ros::waitForShutdown();
        stopped_ = true;
        cancelActions();
        spinner.stop();
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber start_sub_, status_sub_;
    std::mutex status_mutex_;
    ib2_msgs::CtlStatus status_;
    ros::WallTime status_received_;
    ros::ServiceServer stop_service_;
    actionlib::SimpleActionClient<ib2_msgs::CtlCommandAction> command_;
    actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_;
    ros::ServiceClient start_service_, finish_service_, checkpoints_service_;
    std::atomic<bool> started_{false}, stopped_{false};
    std::mutex action_mutex_;
    bool moving_ = false, judging_ = false;
    double server_timeout_, service_timeout_, move_timeout_, judge_timeout_, route_time_limit_;

    void statusCallback(const ib2_msgs::CtlStatus::ConstPtr& message) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_ = *message;
        status_received_ = ros::WallTime::now();
    }

    bool waitController() {
        const auto deadline = ros::WallTime::now() + ros::WallDuration(120.0);
        while (running() && ros::WallTime::now() < deadline) {
            {
                std::lock_guard<std::mutex> lock(status_mutex_);
                const int type = status_.type.type;
                if (!status_received_.isZero() &&
                    (ros::WallTime::now() - status_received_).toSec() < 5.0 &&
                    (type == ib2_msgs::CtlStatusType::KEEP_POSE ||
                     type == ib2_msgs::CtlStatusType::STAND_BY)) return true;
            }
            ros::WallDuration(0.05).sleep();
        }
        ROS_ERROR("Controller did not report a fresh idle status; movement withheld");
        return false;
    }

    bool running() const { return ros::ok() && !stopped_; }

    void cancelActions() {
        std::lock_guard<std::mutex> lock(action_mutex_);
        if (moving_) command_.cancelGoal();
        if (judging_) checkpoint_.cancelGoal();
    }

    bool pause(double seconds) {
        const double end = ros::Time::now().toSec() + seconds;
        const auto wall_end = ros::WallTime::now() + ros::WallDuration(seconds + 10.0);
        while (running() && ros::Time::now().toSec() < end) {
            if (ros::WallTime::now() >= wall_end) throw std::runtime_error("Simulation clock stalled during settling");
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
    bool waitAction(Client& client, double timeout, const char* name) {
        const auto deadline = ros::Time::now() + ros::Duration(timeout);
        auto last_sim = ros::Time::now();
        auto last_tick = ros::WallTime::now();
        while (running()) {
            if (ros::Time::now() != last_sim) {
                last_sim = ros::Time::now();
                last_tick = ros::WallTime::now();
            }
            if (client.getState().isDone()) {
                if (client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) return true;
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

    bool move(const CheckpointTarget& target) {
        if (!waitServer(command_, "/ctl/command") || !waitController()) return false;
        ib2_msgs::CtlCommandGoal goal;
        goal.target = target.pose;
        goal.target.header.stamp = ros::Time::now();
        goal.type.type = ib2_msgs::CtlStatusType::MOVE_TO_ABSOLUTE_TARGET;
        {
            std::lock_guard<std::mutex> lock(action_mutex_);
            if (!running()) return false;
            moving_ = true;
            command_.sendGoal(goal);
        }
        ROS_INFO("Moving to checkpoint %d", target.checkpoint_id);
        const bool done = waitAction(command_, move_timeout_, "Movement");
        std::lock_guard<std::mutex> lock(action_mutex_);
        moving_ = false;
        const auto result = command_.getResult();
        ROS_INFO_STREAM("Checkpoint " << target.checkpoint_id << " movement state="
                        << command_.getState().toString() << " text=" << command_.getState().getText());
        if (command_.getState() == actionlib::SimpleClientGoalState::LOST) stopped_ = true;
        if (!result) ROS_ERROR("Movement returned no result");
        else ROS_INFO("Movement result code: %u", static_cast<unsigned>(result->type));
        return running() && done && result && result->type == ib2_msgs::CtlCommandResult::TERMINATE_SUCCESS;
    }

    bool judge(int id) {
        if (!waitServer(checkpoint_, "/event/checkpoint_passed")) return false;
        krpc_ib2_msgs::CheckpointPassedGoal goal;
        goal.checkpoint_id = id;
        {
            std::lock_guard<std::mutex> lock(action_mutex_);
            if (!running()) return false;
            judging_ = true;
            checkpoint_.sendGoal(goal);
        }
        const bool done = waitAction(checkpoint_, judge_timeout_, "Checkpoint judgement");
        std::lock_guard<std::mutex> lock(action_mutex_);
        judging_ = false;
        const auto result = checkpoint_.getResult();
        if (result) ROS_INFO_STREAM("Checkpoint " << id << ": " << result->message);
        if (!result) ROS_ERROR("Checkpoint judgement returned no result");
        return running() && done && result && result->success;
    }

    bool completeCheckpoint(const CheckpointTarget& target) {
        for (int attempt = 1; running() && attempt <= 3; ++attempt) {
            ROS_INFO("Checkpoint %d attempt %d/3", target.checkpoint_id, attempt);
            if (move(target) && pause(1.5)) {
                if (judge(target.checkpoint_id)) return true;
                if (running() && pause(1.0) && judge(target.checkpoint_id)) return true;
            }
            if (attempt < 3 && running()) {
                ROS_WARN("Checkpoint %d remains pending; retrying after settling", target.checkpoint_id);
                if (!pause(2.0)) return false;
            }
        }
        ROS_ERROR("Checkpoint %d remains incomplete", target.checkpoint_id);
        return false;
    }

    void mission() {
        const auto start = ros::Time::now();
        krpc_ib2_msgs::MissionStart start_request;
        if (!call(start_service_, start_request)) return;
        int goal_id = -1;
        auto targets = resolve(goal_id);
        if (targets.empty()) throw std::runtime_error("No usable checkpoints");
        CheckpointTarget goal;
        bool have_goal = false;
        std::vector<CheckpointTarget> remaining;
        for (const auto& target : targets) {
            if (target.checkpoint_id == goal_id) { goal = target; have_goal = true; }
            else remaining.push_back(target);
        }
        geometry_msgs::Point current;
        current.x = 0.2;
        auto distance = [&current](const CheckpointTarget& t) {
            const auto& p = t.pose.pose.position;
            return std::pow(p.x-current.x, 2) + std::pow(p.y-current.y, 2) + std::pow(p.z-current.z, 2);
        };
        while (running() && !remaining.empty()) {
            if ((ros::Time::now() - start).toSec() > route_time_limit_) break;
            auto next = std::min_element(remaining.begin(), remaining.end(),
                [&distance](const CheckpointTarget& a, const CheckpointTarget& b) { return distance(a) < distance(b); });
            const auto target = *next;
            if (!completeCheckpoint(target))
                throw std::runtime_error("Checkpoint retry limit reached; mission incomplete");
            current = target.pose.pose.position;
            remaining.erase(next);
        }
        if (!running()) return;
        if (!remaining.empty())
            throw std::runtime_error("Route time budget exhausted with checkpoints still pending");
        if (!have_goal || !completeCheckpoint(goal))
            throw std::runtime_error("Goal checkpoint was not confirmed");
        krpc_ib2_msgs::MissionFinished finish_request;
        if (running() && !call(finish_service_, finish_request)) ROS_ERROR("Mission finish was not acknowledged");
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr&) {
        if (started_.exchange(true) || !running()) return;
        try { mission(); }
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
        ROS_INFO("Mission stopped; no further goals will be sent");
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
