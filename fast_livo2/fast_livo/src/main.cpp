#include <fast_livo/liv_mapping_node.h>

// 节点名 fastLivoMapping。参数由 launch 传入 mid360s.yaml 与 camera_pinhole.yaml。
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("fastLivoMapping");
  LivMappingNode mapper(node);
  mapper.initializeSubscribersAndPublishers();
  mapper.run();
  rclcpp::shutdown();
  return 0;
}
