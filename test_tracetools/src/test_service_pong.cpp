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
#include <future>
#include <memory>
#include <thread>

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/utilities.hpp"
#include "rmw/types.h"
#include "std_srvs/srv/empty.hpp"
#include "test_tracetools/mark_process.hpp"

using namespace std::chrono_literals;

// Give up and exit with an error if the request hasn't been handled by then
#define EXCHANGE_TIMEOUT 30s
// Give up and exit with an error if test_service_ping hasn't been discovered by then
#define CLIENT_DISCOVERY_TIMEOUT 10s
// Give up and exit with an error if test_service_ping hasn't gone away by then
#define CLIENT_GONE_TIMEOUT 10s

// Poll until the condition is true; return false if it isn't by the timeout
template<typename ConditionT>
static bool wait_for(ConditionT condition, std::chrono::nanoseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (rclcpp::ok() && !condition()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(10ms);
  }
  return true;
}

// Handle one request; return 0 if test_service_ping got its response and went away, 1 otherwise
static int handle_one_request()
{
  rclcpp::executors::SingleThreadedExecutor exec;
  auto node = rclcpp::Node::make_shared("test_service_pong");
  std::promise<void> responded;

  auto service = node->create_service<std_srvs::srv::Empty>(
    "ping",
    [&](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Empty>> service,
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Empty::Request> request) {
      (void)request;
      RCLCPP_INFO(node->get_logger(), "got request");
      std_srvs::srv::Empty::Response response;
      service->send_response(*request_header, response);
      RCLCPP_INFO(node->get_logger(), "sent response");
      // Stop spinning after this callback is done
      responded.set_value();
    });

  // Don't handle the request until the client has been discovered; otherwise we can't tell
  // when it has exited afterwards.
  if (!wait_for([&]() {return node->count_clients("ping") > 0;}, CLIENT_DISCOVERY_TIMEOUT)) {
    RCLCPP_ERROR(node->get_logger(), "timed out waiting to discover test_service_ping");
    return 1;
  }

  exec.add_node(node);
  const auto spin_ret = exec.spin_until_future_complete(responded.get_future(), EXCHANGE_TIMEOUT);
  if (spin_ret != rclcpp::FutureReturnCode::SUCCESS) {
    if (spin_ret == rclcpp::FutureReturnCode::TIMEOUT) {
      RCLCPP_ERROR(node->get_logger(), "timed out waiting for a request");
    }
    return 1;
  }

  // Deleting the service right after sending the response may drop the response before the
  // client receives it. The client exits once it gets the response, so wait for it to go away.
  if (!wait_for([&]() {return 0u == node->count_clients("ping");}, CLIENT_GONE_TIMEOUT)) {
    RCLCPP_ERROR(node->get_logger(), "timed out waiting for test_service_ping to go away");
    return 1;
  }
  return 0;
}

int main(int argc, char * argv[])
{
  test_tracetools::mark_trace_test_process();

  rclcpp::init(argc, argv);
  const int ret = handle_one_request();
  rclcpp::shutdown();
  return ret;
}
