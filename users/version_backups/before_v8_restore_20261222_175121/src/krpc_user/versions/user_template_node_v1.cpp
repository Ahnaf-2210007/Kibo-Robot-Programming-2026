#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <ib2_msgs/CtlCommandAction.h>
#include <ib2_msgs/CtlStatusType.h>
#include <krpc_ib2_msgs/CheckPoints.h>
#include <krpc_ib2_msgs/MissionFinished.h>
#include <krpc_ib2_msgs/MissionStart.h>
#include <krpc_ib2_msgs/CheckpointPassedAction.h>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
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
        start_sub_ = nh_.subscribe("/ib2_user/start", 1, &UserTemplate::startCallback, this);
        stop_service_ = nh_.advertiseService("/ib2_user/stop", &UserTemplate::stopProcessing, this);
        ros::param::set("/ib2_user/ready", true);
        ROS_INFO("C++ V1 ready: nearest-first checkpoints, then goal");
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
    ros::Subscriber start_sub_;
    ros::ServiceServer stop_service_;
    actionlib::SimpleActionClient<ib2_msgs::CtlCommandAction> command_;
    actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_;
    ros::ServiceClient start_service_, finish_service_, checkpoints_service_;
    std::atomic<bool> started_{false}, stopped_{false};
    std::mutex action_mutex_;
    bool moving_ = false, judging_ = false;

    bool running() const { return ros::ok() && !stopped_; }

    void cancelActions() {
        std::lock_guard<std::mutex> lock(action_mutex_);
        if (moving_) command_.cancelGoal();
        if (judging_) checkpoint_.cancelGoal();
    }

    bool pause(double seconds) {
        const double end = ros::Time::now().toSec() + seconds;
        while (running() && ros::Time::now().toSec() < end) ros::WallDuration(0.05).sleep();
        return running();
    }

    template<class Service>
    bool call(ros::ServiceClient& client, Service& service) {
        client.waitForExistence();
        if (!running() || !client.call(service)) {
            ROS_ERROR_STREAM("Service transport failed: " << client.getService());
            return false;
        }
        ROS_INFO_STREAM(client.getService() << ": success=" << service.response.success
                        << " message=" << service.response.message);
        return running() && service.response.success;
    }

    static std::vector<double> array(const boost::property_tree::ptree& tree) {
        std::vector<double> result;
        for (const auto& item : tree) result.push_back(item.second.get_value<double>());
        return result;
    }

    std::vector<CheckpointTarget> resolve(int& goal_id) {
        krpc_ib2_msgs::CheckPoints service;
        if (!call(checkpoints_service_, service)) return {};
        boost::property_tree::ptree root;
        std::istringstream input(service.response.message);
        boost::property_tree::read_json(input, root);
        goal_id = root.get<int>("goalpoint_id", -1);
        std::vector<CheckpointTarget> targets;
        for (const auto& item : root.get_child("checkpoints")) {
            const auto& cp = item.second;
            auto id = cp.get_optional<int>("checkpoint_id");
            if (!id) id = cp.get_optional<int>("checkpointid");
            if (!id) id = cp.get_optional<int>("id");
            if (!id) continue;
            auto p = array(cp.get_child("position"));
            auto q = array(cp.get_child("attitude.quaternion"));
            if (p.size() != 3 || q.size() != 4) continue;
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
        return targets;
    }

    template<class Client>
    bool waitAction(Client& client) {
        while (running()) {
            if (client.getState().isDone()) return true;
            ros::WallDuration(0.05).sleep();
        }
        client.cancelGoal();
        return false;
    }

    bool move(const CheckpointTarget& target) {
        command_.waitForServer();
        ib2_msgs::CtlCommandGoal goal;
        goal.target = target.pose;
        goal.type.type = ib2_msgs::CtlStatusType::MOVE_TO_ABSOLUTE_TARGET;
        {
            std::lock_guard<std::mutex> lock(action_mutex_);
            if (!running()) return false;
            moving_ = true;
            command_.sendGoal(goal);
        }
        ROS_INFO("Moving to checkpoint %d", target.checkpoint_id);
        const bool done = waitAction(command_);
        std::lock_guard<std::mutex> lock(action_mutex_);
        moving_ = false;
        const auto result = command_.getResult();
        return done && result && result->type == ib2_msgs::CtlCommandResult::TERMINATE_SUCCESS;
    }

    bool judge(int id) {
        checkpoint_.waitForServer();
        krpc_ib2_msgs::CheckpointPassedGoal goal;
        goal.checkpoint_id = id;
        {
            std::lock_guard<std::mutex> lock(action_mutex_);
            if (!running()) return false;
            judging_ = true;
            checkpoint_.sendGoal(goal);
        }
        const bool done = waitAction(checkpoint_);
        std::lock_guard<std::mutex> lock(action_mutex_);
        judging_ = false;
        const auto result = checkpoint_.getResult();
        if (result) ROS_INFO_STREAM("Checkpoint " << id << ": " << result->message);
        return done && result && result->success;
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
            if ((ros::Time::now() - start).toSec() > 270.0) break;
            auto next = std::min_element(remaining.begin(), remaining.end(),
                [&distance](const CheckpointTarget& a, const CheckpointTarget& b) { return distance(a) < distance(b); });
            const auto target = *next;
            remaining.erase(next);
            if (!move(target)) { ROS_WARN("Movement failed: %d", target.checkpoint_id); continue; }
            current = target.pose.pose.position;
            if (!pause(1.5)) return;
            if (!judge(target.checkpoint_id) && pause(1.0)) judge(target.checkpoint_id);
        }
        if (have_goal && running() && move(goal) && pause(1.5)) judge(goal.checkpoint_id);
        krpc_ib2_msgs::MissionFinished finish_request;
        if (running()) call(finish_service_, finish_request);
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr&) {
        if (started_.exchange(true) || !running()) return;
        try { mission(); }
        catch (const std::exception& error) {
            ROS_ERROR_STREAM("Mission failed: " << error.what());
            cancelActions();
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
    UserTemplate user(nh);
    user.run();
    return 0;
}
