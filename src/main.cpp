#include "LIVMapper.h"
#include <cstdio>
#include <exception>
#include <iostream>
#include <memory>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr nh;
  auto mapper = std::unique_ptr<LIVMapper>();
  const auto ros_context_valid = []() {
    const auto context = rclcpp::contexts::get_global_default_context();
    return context && context->is_valid();
  };
  const auto cleanup = [&]() {
    if (mapper)
    {
      mapper->beginShutdown();
    }
    const bool should_shutdown_ros = ros_context_valid();
    mapper.reset();
    nh.reset();
    if (should_shutdown_ros)
    {
      rclcpp::shutdown();
    }
  };

  try
  {
    mapper = std::make_unique<LIVMapper>(nh, "laserMapping");
    {
      image_transport::ImageTransport it_(nh);
      mapper->initializeSubscribersAndPublishers(nh, it_);
      mapper->run(nh);
    }
    cleanup();
    return 0;
  }
  catch (const std::exception &e)
  {
    std::cerr << "FAST-LIVO2 fatal error: " << e.what() << std::endl;
  }
  catch (...)
  {
    std::cerr << "FAST-LIVO2 fatal error: unknown exception." << std::endl;
  }

  cleanup();
  return 1;
}
