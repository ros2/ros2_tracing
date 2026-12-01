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

#include <memory>

#include "rclcpp/executors.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/utilities.hpp"
#include "std_msgs/msg/string.hpp"

/// Reply on the "pong" topic to each message received on the "ping" topic.
class PongNode : public rclcpp::Node
{
public:
  PongNode()
  : Node("pong")
  {
    pub_ = this->create_publisher<std_msgs::msg::String>("pong", rclcpp::QoS(10));
    sub_ = this->create_subscription<std_msgs::msg::String>(
      "ping",
      rclcpp::QoS(10),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "received: %s", msg->data.c_str());
        std_msgs::msg::String reply;
        reply.data = "pong for " + msg->data;
        RCLCPP_INFO(this->get_logger(), "sending: %s", reply.data.c_str());
        pub_->publish(reply);
      });
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PongNode>());
  rclcpp::shutdown();
  return 0;
}
