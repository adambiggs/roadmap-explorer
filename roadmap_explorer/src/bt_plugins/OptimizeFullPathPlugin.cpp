/**
    Copyright 2025 Suchetan Saravanan.

    Licensed to the Apache Software Foundation (ASF) under one
    or more contributor license agreements.  See the NOTICE file
    distributed with this work for additional information
    regarding copyright ownership.  The ASF licenses this file
    to you under the Apache License, Version 2.0 (the
    "License"); you may not use this file except in compliance
    with the License.  You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing,
    software distributed under the License is distributed on an
    "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
    KIND, either express or implied.  See the License for the
    specific language governing permissions and limitations
    under the License.
*/

#include "roadmap_explorer/bt_plugins/OptimizeFullPathPlugin.hpp"
#include "roadmap_explorer/CostAssigner.hpp"
#include "roadmap_explorer/Parameters.hpp"
#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>

namespace roadmap_explorer
{
    class OptimizeFullPathBT : public BT::SyncActionNode
    {
    public:
    OptimizeFullPathBT(
        const std::string & name, const BT::NodeConfiguration & config,
        std::shared_ptr<FullPathOptimizer> full_path_optimizer,
        std::shared_ptr<CostAssigner> cost_assigner,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> explore_costmap_ros,
        std::shared_ptr<nav2_util::LifecycleNode> node)
    : BT::SyncActionNode(name, config)
    {
        explore_costmap_ros_ = explore_costmap_ros;
        full_path_optimizer_ = full_path_optimizer;
        cost_assigner_ = cost_assigner;
        node_ = node;
        LOG_INFO("OptimizeFullPathBT Constructor");
    }

    void blacklistFrontier(const FrontierPtr & frontier, BT::Blackboard::Ptr blackboard)
    {
        auto blacklisted_frontiers = blackboard->get<std::shared_ptr<std::vector<FrontierPtr>>>(
            "blacklisted_frontiers");
        blacklisted_frontiers->push_back(frontier);
    }

    BT::NodeStatus tick() override
    {
        EventLoggerInstance.startEvent("OptimizeFullPathBT");
        LOG_FLOW("MODULE OptimizeFullPathBT");
        std::vector<FrontierPtr> globalFrontierList;
        getInput<std::vector<FrontierPtr>>("frontier_costs_result", globalFrontierList);
        geometry_msgs::msg::PoseStamped robotP;
        geometry_msgs::msg::PoseStamped robotP3D;
        if (!config().blackboard->get<geometry_msgs::msg::PoseStamped>("latest_robot_pose", robotP)) {
        // Handle the case when "latest_robot_pose" is not found
        LOG_FATAL("Failed to retrieve latest_robot_pose from blackboard.");
        throw RoadmapExplorerException("Failed to retrieve latest_robot_pose from blackboard.");
        }
        FrontierPtr allocatedFrontier = std::make_shared<Frontier>();
        FrontierPtr abandonedFrontier;
        bool used_one_turn = false;
        config().blackboard->get("one_turn_recovery", used_one_turn);
        const auto cost_assigner = cost_assigner_;
        auto return_state = full_path_optimizer_->getNextGoal(
        globalFrontierList, allocatedFrontier, abandonedFrontier, robotP, used_one_turn,
        [cost_assigner](const geometry_msgs::msg::Point & point) {
            return cost_assigner->excludes(point);
        });
        if (abandonedFrontier) {
        blacklistFrontier(abandonedFrontier, config().blackboard);
        }
        if (return_state) {
        setOutput<FrontierPtr>("allocated_frontier", allocatedFrontier);
        } else {
        EventLoggerInstance.endEvent("OptimizeFullPathBT", 0);
        const bool any_left = std::any_of(
            globalFrontierList.begin(), globalFrontierList.end(), [](const FrontierPtr & frontier) {
            return frontier->isAchievable() && !frontier->isBlacklisted();
            });
        if (!any_left) {
            // Every achievable frontier is at a reached or set-aside goal, so
            // widen the search as when none was achievable, and finish at the
            // limit.
            LOG_INFO("Only frontiers at goals already reached or set aside are left.");
            config().blackboard->set<ExplorationErrorCode>(
            "error_code_id", ExplorationErrorCode::NO_ACHIEVABLE_FRONTIERS_LEFT);
            return BT::NodeStatus::FAILURE;
        }
        LOG_INFO("Full path optimization failed.");
        config().blackboard->set<ExplorationErrorCode>(
            "error_code_id", ExplorationErrorCode::FULL_PATH_OPTIMIZATION_FAILURE);
        return BT::NodeStatus::FAILURE;
        }
        EventLoggerInstance.endEvent("OptimizeFullPathBT", 0);
        setOutput<FrontierPtr>("allocated_frontier", allocatedFrontier);

        nav_msgs::msg::Path path;
        if (!full_path_optimizer_->refineAndPublishPath(robotP, allocatedFrontier, path)) {
        LOG_ERROR(
            "Failed to refine and publish path between robotP: " << robotP.pose.position.x << ", " << robotP.pose.position.y << " and " <<
            allocatedFrontier);
        config().blackboard->set<ExplorationErrorCode>(
            "error_code_id", ExplorationErrorCode::REFINED_PATH_COMPUTATION_FAILURE);
        // A goal held through the lost grace was not in this search, so the
        // failure may be as passing as the miss: drop it without blacklisting
        // it for the session.
        if (!full_path_optimizer_->goalMissing()) {
            blacklistFrontier(allocatedFrontier, config().blackboard);
        }
        // The recovery retry reuses this frontier list, so drop the goal and
        // keep the retry from choosing a frontier at it. The goal sent is the
        // committed point, not a frontier of the list.
        const auto & failed = allocatedFrontier->getGoalPoint();
        const double radius =
            parameterInstance.getValue<double>("fullPathOptimizer.goal_match_radius");
        allocatedFrontier->setBlacklisted(true);
        for (auto & frontier : globalFrontierList) {
            const auto & point = frontier->getGoalPoint();
            if (std::hypot(point.x - failed.x, point.y - failed.y) <= radius) {
            frontier->setBlacklisted(true);
            }
        }
        full_path_optimizer_->clearGoal();
        return BT::NodeStatus::FAILURE;
        }
        setOutput<nav_msgs::msg::Path>("optimized_path", path);
        return BT::NodeStatus::SUCCESS;
    }

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::vector<FrontierPtr>>("frontier_costs_result"),
        BT::OutputPort<FrontierPtr>("allocated_frontier"),
        BT::OutputPort<nav_msgs::msg::Path>("optimized_path")};
    }

    std::shared_ptr<FullPathOptimizer> full_path_optimizer_;
    std::shared_ptr<CostAssigner> cost_assigner_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> explore_costmap_ros_;
    std::shared_ptr<nav2_util::LifecycleNode> node_;
    };

    OptimizeFullPathPlugin::OptimizeFullPathPlugin()
    {
    }

    OptimizeFullPathPlugin::~OptimizeFullPathPlugin()
    {
    }

    void OptimizeFullPathPlugin::registerNodes(BT::BehaviorTreeFactory &factory, std::shared_ptr<BTContext> context)
    {
        BT::NodeBuilder builder =
            [context](const std::string &name, const BT::NodeConfiguration &config)
        {
            return std::make_unique<OptimizeFullPathBT>(
                name, 
                config, 
                context->full_path_optimizer,
                context->cost_assigner,
                context->explore_costmap_ros,
                context->node);
        };
        factory.registerBuilder<OptimizeFullPathBT>("OptimizeFullPath", builder);
    }
}

PLUGINLIB_EXPORT_CLASS(
    roadmap_explorer::OptimizeFullPathPlugin,
    roadmap_explorer::BTPlugin)
