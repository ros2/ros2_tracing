// Copyright 2019 Robert Bosch GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/executors.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/utilities.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

/// Periodically publish a message on the "ping" topic and print the replies from "pong".
class PingNode : public rclcpp::Node
{
public:
  PingNode()
  : Node("ping")
  {
    sub_ = this->create_subscription<std_msgs::msg::String>(
      "pong",
      rclcpp::QoS(10),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "received: %s", msg->data.c_str());
      });
    pub_ = this->create_publisher<std_msgs::msg::String>("ping", rclcpp::QoS(10));
    timer_ = this->create_wall_timer(
      500ms,
      [this]() {
        std_msgs::msg::String msg;
        msg.data = "ping " + std::to_string(count_++);
        RCLCPP_INFO(this->get_logger(), "sending: %s", msg.data.c_str());
        pub_->publish(msg);
      });
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  size_t count_ = 0;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PingNode>());
  rclcpp::shutdown();
  return 0;
}
