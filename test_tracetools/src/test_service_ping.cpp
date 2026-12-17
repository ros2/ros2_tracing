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

#include "rclcpp/client.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"
#include "std_srvs/srv/empty.hpp"
#include "test_tracetools/mark_process.hpp"

using namespace std::chrono_literals;

// Give up and exit with an error if the service isn't available by then
#define SERVICE_TIMEOUT 10s
// Give up and exit with an error if no response is received by then
#define RESPONSE_TIMEOUT 30s

int main(int argc, char * argv[])
{
  test_tracetools::mark_trace_test_process();

  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("test_service_ping");

  auto client = node->create_client<std_srvs::srv::Empty>("ping");
  RCLCPP_INFO(node->get_logger(), "waiting for service");
  if (!client->wait_for_service(SERVICE_TIMEOUT)) {
    RCLCPP_ERROR(node->get_logger(), "timed out waiting for service");
    return 1;
  }

  auto request = std::make_shared<std_srvs::srv::Empty::Request>();
  auto result_future = client->async_send_request(request);
  RCLCPP_INFO(node->get_logger(), "sent request");
  const auto ret = rclcpp::spin_until_future_complete(node, result_future, RESPONSE_TIMEOUT);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    if (ret == rclcpp::FutureReturnCode::TIMEOUT) {
      RCLCPP_ERROR(node->get_logger(), "timed out waiting for a response");
    }
    client->remove_pending_request(result_future);
    return 1;
  }
  auto result = result_future.get();
  RCLCPP_INFO(node->get_logger(), "got response");
  rclcpp::shutdown();
  return 0;
}
