#include "pb2025_sentry_behavior/pb2025_sentry_behavior_server.hpp"

#include <filesystem>
#include <fstream>

#include "std_msgs/msg/string.hpp"
#include "behaviortree_cpp/xml_parsing.h"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pb2025_sentry_behavior/tools/navigation_goal_state.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "pb_rm_interfaces/msg/event_data.hpp"
#include "pb_rm_interfaces/msg/game_robot_hp.hpp"
#include "pb_rm_interfaces/msg/game_status.hpp"
#include "pb_rm_interfaces/msg/rfid_status.hpp"
#include "pb_rm_interfaces/msg/robot_status.hpp"//引入这些自定义消息类型的接口
namespace pb2025_sentry_behavior
{

template <typename T>
void SentryBehaviorServer::subscribe(
  const std::string & topic, const std::string & bb_key, const rclcpp::QoS & qos)
{
  auto sub = node()->create_subscription<T>(
    topic, qos,//topic话题名称，qos服务质量
    [this, bb_key](const typename T::SharedPtr msg) { globalBlackboard()->set(bb_key, *msg); });
  subscriptions_.push_back(sub);
}//模板函数
//详细解释：创建一个订阅者，订阅类型T（模板函数）的消息类型的函数，对于lambda函数--回调函数每次订阅到话题之后执行这个函数，[]捕获列表，匿名函数可以直接使用this（当前实例对象）和bb_key（黑板键名），const typename T::SharedPtr msg--参数，传入ros2的话题指针，{ globalBlackboard()->set(bb_key, *msg); }执行体，在全局黑板写入字典--bb_key：*msg
SentryBehaviorServer::SentryBehaviorServer(const rclcpp::NodeOptions & options)
: TreeExecutionServer(options)
{
  node()->declare_parameter("use_cout_logger", false);//声明参数
  node()->get_parameter("use_cout_logger", use_cout_logger_);//从use_cout_logger_获取参数
  node()->declare_parameter<std::string>("entry_goal", "");
  node()->declare_parameter<std::string>("patrol_waypoint_file", "");
  node()->declare_parameter<std::string>("home_goal", "");
  if (!node()->has_parameter("semantic_enabled")) {
    node()->declare_parameter<bool>("semantic_enabled", false);
  }
  if (!node()->has_parameter("semantic_map_file")) {
    node()->declare_parameter<std::string>("semantic_map_file", "");
  }
  if (!node()->has_parameter("allowed_regions")) {
    node()->declare_parameter<std::vector<std::string>>(
      "allowed_regions", std::vector<std::string>{});
  }
  std::string entry_goal;
  std::string patrol_waypoint_file;
  std::string home_goal;
  node()->get_parameter("entry_goal", entry_goal);
  node()->get_parameter("patrol_waypoint_file", patrol_waypoint_file);
  node()->get_parameter("home_goal", home_goal);

  if (node()->get_parameter("semantic_enabled").as_bool()) {
    std::string error;
    if (pursuit_regions_.load(
          node()->get_parameter("semantic_map_file").as_string(),
          node()->get_parameter("allowed_regions").as_string_array(), error)) {
      rclcpp::QoS marker_qos(1);
      marker_qos.transient_local();
      pursuit_regions_pub_ = node()->create_publisher<visualization_msgs::msg::MarkerArray>(
        "debug_pursuit_region", marker_qos);
      publishPursuitRegions();
      pursuit_regions_timer_ = node()->create_wall_timer(
        std::chrono::seconds(1), [this]() { publishPursuitRegions(); });
    } else {
      RCLCPP_ERROR(node()->get_logger(), "Could not load pursuit regions: %s", error.c_str());
    }
  }

  globalBlackboard()->set("entry_goal", entry_goal);
  globalBlackboard()->set("patrol_waypoint_file", patrol_waypoint_file);
  globalBlackboard()->set("home_goal", home_goal);

  subscribe<pb_rm_interfaces::msg::EventData>("referee/event_data", "referee_eventData");
  subscribe<pb_rm_interfaces::msg::GameRobotHP>("referee/all_robot_hp", "referee_allRobotHP");
  subscribe<pb_rm_interfaces::msg::GameStatus>("referee/game_status", "referee_gameStatus");
  subscribe<pb_rm_interfaces::msg::RfidStatus>("referee/rfid_status", "referee_rfidStatus");
  subscribe<pb_rm_interfaces::msg::RobotStatus>("referee/robot_status", "referee_robotStatus");
  auto vision_sub = node()->create_subscription<std_msgs::msg::String>(
    "auto_aim_target_pos", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
      globalBlackboard()->set("vision_string_data", *msg);
    });
  subscriptions_.push_back(vision_sub);
  subscribe<geometry_msgs::msg::Twist>("cmd_vel", "cmd_vel");
  auto costmap_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();//rclcpp::KeepLast(1)：队列深度为1；transient_local()：暂时保留/本地持久化；reliable()：可靠传递--必须把消息传到
  subscribe<nav_msgs::msg::OccupancyGrid>(
    "global_costmap/costmap", "nav_globalCostmap", costmap_qos);//订阅话题，把收到的话题的数据传入全局的黑板的键中--字典键值对模式
}//构造函数

void SentryBehaviorServer::publishPursuitRegions()
{
  visualization_msgs::msg::MarkerArray markers;
  int marker_id = 0;
  for (const auto & region : pursuit_regions_.regions()) {
    visualization_msgs::msg::Marker outline;
    outline.header.frame_id = "map";
    outline.header.stamp = node()->now();
    outline.ns = "pursuit_regions";
    outline.id = marker_id++;
    outline.type = visualization_msgs::msg::Marker::LINE_STRIP;
    outline.action = visualization_msgs::msg::Marker::ADD;
    outline.pose.orientation.w = 1.0;
    outline.scale.x = 0.07;
    outline.color.r = 0.0;
    outline.color.g = 1.0;
    outline.color.b = 1.0;
    outline.color.a = 1.0;
    for (const auto & point : region.points) {
      geometry_msgs::msg::Point vertex;
      vertex.x = point.first;
      vertex.y = point.second;
      vertex.z = 0.08;
      outline.points.push_back(vertex);
    }
    if (!outline.points.empty()) {
      outline.points.push_back(outline.points.front());
      markers.markers.push_back(outline);
    }

    visualization_msgs::msg::Marker label;
    label.header = outline.header;
    label.ns = "pursuit_region_labels";
    label.id = marker_id++;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.orientation.w = 1.0;
    for (const auto & point : region.points) {
      label.pose.position.x += point.first;
      label.pose.position.y += point.second;
    }
    label.pose.position.x /= region.points.size();
    label.pose.position.y /= region.points.size();
    label.pose.position.z = 0.18;
    label.scale.z = 0.32;
    label.color.r = 1.0;
    label.color.g = 1.0;
    label.color.b = 1.0;
    label.color.a = 1.0;
    label.text = region.id;
    markers.markers.push_back(label);
  }
  pursuit_regions_pub_->publish(markers);
}

bool SentryBehaviorServer::onGoalReceived(
  const std::string & tree_name, const std::string & payload)
{
  RCLCPP_INFO(
    node()->get_logger(), "onGoalReceived with tree name '%s' with payload '%s'", tree_name.c_str(),
    payload.c_str());
  return true;
}//收到行为树（启动前--配置阶段）

void SentryBehaviorServer::onTreeCreated(BT::Tree & tree)
{
  clearPublishedNavigationGoal(*globalBlackboard());
  if (use_cout_logger_) {
    logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
  }
  tick_count_ = 0;
}//创建行为树（tick_count_次数初始化为0）--每次创建树或者重新开始任务的时候，把计数器清零

std::optional<BT::NodeStatus> SentryBehaviorServer::onLoopAfterTick(BT::NodeStatus /*status*/)
{
  ++tick_count_;
  return std::nullopt;
}//循环中（即在执行行为树中）--每完成一次行为树逻辑tick_count_加1，返回std::nullopt表示不要打断行为树（无论成功或者失败）

std::optional<std::string> SentryBehaviorServer::onTreeExecutionCompleted(
  BT::NodeStatus status, bool was_cancelled)
{
  RCLCPP_INFO(
    node()->get_logger(), "onTreeExecutionCompleted with status=%d (canceled=%d) after %d ticks",
    static_cast<int>(status), was_cancelled, tick_count_);
  logger_cout_.reset();//销毁logger_cout_(不再记录日志)
  std::string result = treeName() +
                       " tree completed with status=" + std::to_string(static_cast<int>(status)) +
                       " after " + std::to_string(tick_count_) + " ticks";//std::to_string转化成字符串去拼接
  return result;
}//结束收尾工作，返回结果

}  // namespace pb2025_sentry_behavior

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto action_server = std::make_shared<pb2025_sentry_behavior::SentryBehaviorServer>(options);//创建服务类对象

  RCLCPP_INFO(action_server->node()->get_logger(), "Starting SentryBehaviorServer");

  rclcpp::executors::MultiThreadedExecutor exec(
    rclcpp::ExecutorOptions(), 0, false, std::chrono::milliseconds(250));
  exec.add_node(action_server->node());
  exec.spin();
  exec.remove_node(action_server->node());//多线程执行器

  // Groot2 editor requires a model of your registered Nodes.
  // You don't need to write that by hand, it can be automatically
  // generated using the following command.
  std::string xml_models = BT::writeTreeNodesModelXML(action_server->factory());

  // Save the XML models to a file
  std::ofstream file(std::filesystem::path(ROOT_DIR) / "behavior_trees" / "models.xml");
  file << xml_models;//自动保存行为树节点模型xml文件--把所有“已注册的C++节点”自动导出成一个 XML 文件

  rclcpp::shutdown();
}
