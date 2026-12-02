#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "roadmap_explorer/bt_plugins/UpdateBoundaryPlugin.hpp"
#include "roadmap_explorer/CostAssigner.hpp"
#include "roadmap_explorer/Parameters.hpp"

#ifdef ROS_DISTRO_HUMBLE
  #include <behaviortree_cpp_v3/bt_factory.h>
#elif ROS_DISTRO_JAZZY || ROS_DISTRO_KILTED
  #include <behaviortree_cpp/bt_factory.h>
#else
  #error "Unsupported ROS distro"
#endif

#include "rclcpp/rclcpp.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"

namespace roadmap_explorer
{

// The explorer's node runs with intra-process comms (main.cpp), and the boundary
// topic is latched. rclcpp refuses an intra-process transient_local subscription,
// so these tests build the node the same way.
class UpdateBoundaryPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<nav2_util::LifecycleNode>(
      "test_update_boundary_node", "",
      rclcpp::NodeOptions().use_intra_process_comms(true));

    ParameterHandler::createInstance();
    parameterInstance.makeParameters(node_);
    parameterInstance.setValue(
      "explorationBT.exploration_boundary_topic", std::string(kTopic));

    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_boundary_costmap");
    costmap_ros_->on_configure(rclcpp_lifecycle::State());
    costmap_ros_->getCostmap()->resizeMap(20, 20, 0.5, -5.0, -5.0);

    context_ = std::make_shared<BTContext>();
    context_->node = node_;
    context_->explore_costmap_ros = costmap_ros_;
    context_->cost_assigner = std::make_shared<CostAssigner>(costmap_ros_, node_);

    factory_ = std::make_unique<BT::BehaviorTreeFactory>();
    plugin_.registerNodes(*factory_, context_);
  }

  void TearDown() override
  {
    factory_.reset();
    context_.reset();
    costmap_ros_.reset();
    node_.reset();
    ParameterHandler::destroyInstance();
    rclcpp::shutdown();
  }

  static constexpr const char * kTopic = "/test/explore_boundary";

  std::shared_ptr<nav2_util::LifecycleNode> node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<BTContext> context_;
  std::unique_ptr<BT::BehaviorTreeFactory> factory_;
  UpdateBoundaryPlugin plugin_;
};

TEST_F(UpdateBoundaryPluginTest, SubscribesToLatchedTopicOnIntraProcessNode)
{
  BT::NodeConfiguration config;
  EXPECT_NO_THROW(
    factory_->instantiateTreeNode("UpdateBoundaryPolygon", "UpdateBoundaryPolygon", config));
}

TEST_F(UpdateBoundaryPluginTest, ReceivesBoundaryLatchedBeforeTheSessionStarts)
{
  auto publisher_node = std::make_shared<rclcpp::Node>("test_boundary_publisher");
  auto publisher = publisher_node->create_publisher<geometry_msgs::msg::PolygonStamped>(
    kTopic, rclcpp::QoS(1).reliable().transient_local());
  geometry_msgs::msg::PolygonStamped boundary;
  boundary.header.frame_id = "map";
  const std::pair<float, float> corners[] = {{-1.0f, -1.0f}, {-1.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, -1.0f}};
  for (const auto & corner : corners) {
    geometry_msgs::msg::Point32 point;
    point.x = corner.first;
    point.y = corner.second;
    boundary.polygon.points.push_back(point);
  }
  publisher->publish(boundary);

  BT::NodeConfiguration config;
  auto bt_node =
    factory_->instantiateTreeNode("UpdateBoundaryPolygon", "UpdateBoundaryPolygon", config);
  ASSERT_NE(bt_node, nullptr);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  BT::NodeStatus status = BT::NodeStatus::FAILURE;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (status != BT::NodeStatus::SUCCESS && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(100));
    status = bt_node->executeTick();
  }
  EXPECT_EQ(status, BT::NodeStatus::SUCCESS);
}

}  // namespace roadmap_explorer
