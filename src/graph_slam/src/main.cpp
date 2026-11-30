#include "rclcpp/rclcpp.hpp"
#include "graph_slam/graph_slam_node.hpp"

#include <thread>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <execinfo.h>
#include <unistd.h>

namespace
{
// Minimaler SIGSEGV-Handler: gibt einen symbolisierten C-Backtrace direkt
// auf stderr aus (async-signal-safe: backtrace_symbols_fd statt printf).
// So ist der Absturz-Ort auch ohne interaktives gdb im ros2-launch-Log
// sichtbar. Danach wird der Default-Handler reaktiviert und das Signal
// erneut ausgeloest (exit code bleibt -11, Core-Dump weiterhin moeglich).
void segv_handler(int sig)
{
  constexpr int kMaxFrames = 64;
  void * frames[kMaxFrames];
  const int n = backtrace(frames, kMaxFrames);
  const char msg[] = "\n*** graph_slam_node: SIGSEGV caught, backtrace ***\n";
  (void)!write(STDERR_FILENO, msg, sizeof(msg) - 1);
  backtrace_symbols_fd(frames, n, STDERR_FILENO);
  std::signal(sig, SIG_DFL);
  std::raise(sig);
}
}  // namespace

int main(int argc, char * argv[])
{
	//std::fprintf(stderr, "[debug] PID=%d waiting for debugger attach...\n", getpid());
	//std::this_thread::sleep_for(std::chrono::seconds(20));

  std::signal(SIGSEGV, segv_handler);

  rclcpp::init(argc, argv);

  auto node = std::make_shared<graph_slam::GraphSlamNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
