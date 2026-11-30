#include <memory>
#include <thread>
#include <chrono>
#include <unistd.h>
#include <cstdio>

#include "rclcpp/rclcpp.hpp"
#include "graph_slam/testdata_replay_node.hpp"

int main(int argc, char ** argv)
{
	//std::fprintf(stderr, "[debug] PID=%d waiting for debugger attach...\n", getpid());
	//std::this_thread::sleep_for(std::chrono::seconds(20));

  rclcpp::init(argc, argv);
  auto node = std::make_shared<graph_slam::TestdataReplayNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
