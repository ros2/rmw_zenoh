// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <test_msgs/msg/empty.hpp>

using namespace std::chrono_literals;

class TestMatchedCountDuringGraphChange : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }
};

// Regression test: counting the matched endpoints of a publisher or a
// subscription must be safe while endpoints of the same topic come and go.
//
// rclcpp counts the matched subscriptions on every publish() of a publisher
// with intra-process communication. GraphCache iterated over the topic data
// without graph_mutex_, while a zenoh thread erased the entry of a destroyed
// endpoint from the same map: a use after free that crashed the publisher.
TEST_F(TestMatchedCountDuringGraphChange, CountWhileEndpointsComeAndGo)
{
  constexpr char topic[] = "matched_count_during_graph_change";
  auto node = std::make_shared<rclcpp::Node>("matched_count_node");
  auto pub = node->create_publisher<test_msgs::msg::Empty>(topic, 10);
  auto sub = node->create_subscription<test_msgs::msg::Empty>(
    topic, 10, [](test_msgs::msg::Empty::ConstSharedPtr) {});

  std::atomic<bool> stop{false};
  std::vector<std::thread> counters;
  for (int i = 0; i < 2; ++i) {
    counters.emplace_back([&]() {
        while (!stop) {
          pub->get_subscription_count();
        }
      });
    counters.emplace_back([&]() {
        while (!stop) {
          sub->get_publisher_count();
        }
      });
  }

  // A depth that no other endpoint uses gives the endpoint its own entry in the
  // graph cache, which is erased when the endpoint is destroyed.
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  for (size_t depth = 11; std::chrono::steady_clock::now() < deadline; ++depth) {
    auto other_sub = node->create_subscription<test_msgs::msg::Empty>(
      topic, rclcpp::QoS(depth), [](test_msgs::msg::Empty::ConstSharedPtr) {});
    auto other_pub = node->create_publisher<test_msgs::msg::Empty>(topic, rclcpp::QoS(depth));
  }

  stop = true;
  for (auto & counter : counters) {
    counter.join();
  }
}
