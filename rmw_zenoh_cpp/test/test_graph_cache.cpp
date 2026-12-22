// Copyright 2026 TriOrb, Inc.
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

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "detail/event.hpp"
#include "detail/graph_cache.hpp"
#include "detail/liveliness_utils.hpp"

#include "rmw/qos_profiles.h"

#include <zenoh.hxx>

using rmw_zenoh_cpp::GraphCache;
using rmw_zenoh_cpp::rmw_zenoh_event_type_t;
using rmw_zenoh_cpp::liveliness::ConstEntityPtr;
using rmw_zenoh_cpp::liveliness::Entity;
using rmw_zenoh_cpp::liveliness::EntityType;
using rmw_zenoh_cpp::liveliness::NodeInfo;
using rmw_zenoh_cpp::liveliness::TopicInfo;

namespace
{
constexpr std::size_t kDomainId = 0;
const char kTopicName[] = "/chatter";
const char kTypeName[] = "test_msgs::msg::dds_::Foo_";
const char kTypeHashA[] =
  "RIHS01_5d9668d716b2aab6e9edc4ab869e2709242bc14b5160006114dc4c5faf157f28";
const char kTypeHashB[] =
  "RIHS01_5fdd7075e8d5f2981b8b3d856a22fb25685f10eca3280bcf44536188cfbba3fc";

zenoh::Id make_zid(uint8_t seed)
{
  ::z_id_t raw{};
  for (uint8_t i = 0; i < sizeof(raw.id); ++i) {
    raw.id[i] = static_cast<uint8_t>(seed + i + 1);
  }
  return zenoh::interop::as_copyable_cpp_ref<zenoh::Id>(&raw);
}

ConstEntityPtr make_endpoint(
  const zenoh::Id & zid,
  const std::string & id,
  EntityType type,
  const char * type_hash,
  const rmw_qos_profile_t & qos = rmw_qos_profile_default)
{
  ConstEntityPtr entity = Entity::make(
    zid, id, id, type, NodeInfo(kDomainId, "/", "node_" + id, "/"),
    TopicInfo(kDomainId, kTopicName, kTypeName, type_hash, qos));
  EXPECT_NE(entity, nullptr);
  return entity;
}

// Records the changes that the GraphCache reports for one event of one entity.
struct EventRecorder
{
  std::vector<int32_t> changes;

  void listen(GraphCache & graph_cache, const ConstEntityPtr & entity, rmw_zenoh_event_type_t type)
  {
    graph_cache.set_qos_event_callback(
      entity->gid_hash(), type, [this](int32_t change) {changes.push_back(change);});
  }
};

class TestGraphCacheMatchedEvents : public ::testing::Test
{
protected:
  const zenoh::Id local_zid_ = make_zid(0x10);
  const zenoh::Id remote_zid_ = make_zid(0x40);
  GraphCache graph_cache_{local_zid_};
};
}  // namespace

TEST_F(TestGraphCacheMatchedEvents, SameTypeHashIsMatched)
{
  ConstEntityPtr local_sub = make_endpoint(local_zid_, "1", EntityType::Subscription, kTypeHashA);
  ConstEntityPtr remote_pub = make_endpoint(remote_zid_, "2", EntityType::Publisher, kTypeHashA);
  EventRecorder sub_matched;
  sub_matched.listen(graph_cache_, local_sub, rmw_zenoh_cpp::ZENOH_EVENT_SUBSCRIPTION_MATCHED);

  graph_cache_.parse_put(local_sub->liveliness_keyexpr());
  graph_cache_.parse_put(remote_pub->liveliness_keyexpr());
  EXPECT_EQ(sub_matched.changes, std::vector<int32_t>({1}));

  graph_cache_.parse_del(remote_pub->liveliness_keyexpr());
  EXPECT_EQ(sub_matched.changes, std::vector<int32_t>({1, -1}));
}

TEST_F(TestGraphCacheMatchedEvents, RemotePublisherWithDifferentTypeHashIsNotMatched)
{
  ConstEntityPtr local_sub = make_endpoint(local_zid_, "1", EntityType::Subscription, kTypeHashA);
  ConstEntityPtr remote_pub = make_endpoint(remote_zid_, "2", EntityType::Publisher, kTypeHashB);
  EventRecorder sub_matched;
  sub_matched.listen(graph_cache_, local_sub, rmw_zenoh_cpp::ZENOH_EVENT_SUBSCRIPTION_MATCHED);

  graph_cache_.parse_put(local_sub->liveliness_keyexpr());
  graph_cache_.parse_put(remote_pub->liveliness_keyexpr());
  // Removing a publisher that was never matched must not decrement the matched count.
  graph_cache_.parse_del(remote_pub->liveliness_keyexpr());
  EXPECT_TRUE(sub_matched.changes.empty());
}

TEST_F(TestGraphCacheMatchedEvents, RemoteSubscriptionWithDifferentTypeHashIsNotMatched)
{
  ConstEntityPtr local_pub = make_endpoint(local_zid_, "1", EntityType::Publisher, kTypeHashA);
  ConstEntityPtr remote_sub = make_endpoint(
    remote_zid_, "2", EntityType::Subscription, kTypeHashB);
  EventRecorder pub_matched;
  pub_matched.listen(graph_cache_, local_pub, rmw_zenoh_cpp::ZENOH_EVENT_PUBLICATION_MATCHED);

  graph_cache_.parse_put(local_pub->liveliness_keyexpr());
  graph_cache_.parse_put(remote_sub->liveliness_keyexpr());
  // Removing a subscription that was never matched must not decrement the matched count.
  graph_cache_.parse_del(remote_sub->liveliness_keyexpr());
  EXPECT_TRUE(pub_matched.changes.empty());
}

TEST_F(TestGraphCacheMatchedEvents, RemovingUnknownPublisherIsNotReported)
{
  ConstEntityPtr local_sub = make_endpoint(local_zid_, "1", EntityType::Subscription, kTypeHashA);
  ConstEntityPtr remote_node = Entity::make(
    remote_zid_, "2", "2", EntityType::Node, NodeInfo(kDomainId, "/", "node_2", "/"));
  ASSERT_NE(remote_node, nullptr);
  ConstEntityPtr remote_pub = make_endpoint(remote_zid_, "2", EntityType::Publisher, kTypeHashA);
  EventRecorder sub_matched;
  sub_matched.listen(graph_cache_, local_sub, rmw_zenoh_cpp::ZENOH_EVENT_SUBSCRIPTION_MATCHED);

  graph_cache_.parse_put(local_sub->liveliness_keyexpr());
  graph_cache_.parse_put(remote_node->liveliness_keyexpr());
  // The node is known, but the token for the deletion of its publisher arrives before the one
  // for its creation.
  graph_cache_.parse_del(remote_pub->liveliness_keyexpr());
  EXPECT_TRUE(sub_matched.changes.empty());
}

TEST_F(TestGraphCacheMatchedEvents, RemovingUnknownSubscriptionIsNotReported)
{
  ConstEntityPtr local_pub = make_endpoint(local_zid_, "1", EntityType::Publisher, kTypeHashA);
  ConstEntityPtr remote_node = Entity::make(
    remote_zid_, "2", "2", EntityType::Node, NodeInfo(kDomainId, "/", "node_2", "/"));
  ASSERT_NE(remote_node, nullptr);
  ConstEntityPtr remote_sub = make_endpoint(
    remote_zid_, "2", EntityType::Subscription, kTypeHashA);
  EventRecorder pub_matched;
  pub_matched.listen(graph_cache_, local_pub, rmw_zenoh_cpp::ZENOH_EVENT_PUBLICATION_MATCHED);

  graph_cache_.parse_put(local_pub->liveliness_keyexpr());
  graph_cache_.parse_put(remote_node->liveliness_keyexpr());
  graph_cache_.parse_del(remote_sub->liveliness_keyexpr());
  EXPECT_TRUE(pub_matched.changes.empty());
}

TEST_F(TestGraphCacheMatchedEvents, NewPublisherIsNotMatchedWithDifferentTypeHash)
{
  ConstEntityPtr remote_sub_a = make_endpoint(
    remote_zid_, "1", EntityType::Subscription, kTypeHashA);
  ConstEntityPtr remote_sub_b = make_endpoint(
    remote_zid_, "2", EntityType::Subscription, kTypeHashB);
  ConstEntityPtr local_pub = make_endpoint(local_zid_, "3", EntityType::Publisher, kTypeHashA);
  EventRecorder pub_matched;
  pub_matched.listen(graph_cache_, local_pub, rmw_zenoh_cpp::ZENOH_EVENT_PUBLICATION_MATCHED);

  graph_cache_.parse_put(remote_sub_a->liveliness_keyexpr());
  graph_cache_.parse_put(remote_sub_b->liveliness_keyexpr());
  graph_cache_.parse_put(local_pub->liveliness_keyexpr());
  // Only the subscription with the same type hash is matched.
  EXPECT_EQ(pub_matched.changes, std::vector<int32_t>({1}));

  graph_cache_.parse_del(remote_sub_b->liveliness_keyexpr());
  EXPECT_EQ(pub_matched.changes, std::vector<int32_t>({1}));
  graph_cache_.parse_del(remote_sub_a->liveliness_keyexpr());
  EXPECT_EQ(pub_matched.changes, std::vector<int32_t>({1, -1}));
}

TEST_F(TestGraphCacheMatchedEvents, NewPublisherIsCountedOnceOverQosSettings)
{
  ConstEntityPtr remote_sub_reliable = make_endpoint(
    remote_zid_, "1", EntityType::Subscription, kTypeHashA, rmw_qos_profile_default);
  ConstEntityPtr remote_sub_best_effort = make_endpoint(
    remote_zid_, "2", EntityType::Subscription, kTypeHashA, rmw_qos_profile_sensor_data);
  ConstEntityPtr local_pub = make_endpoint(local_zid_, "3", EntityType::Publisher, kTypeHashA);
  EventRecorder pub_matched;
  pub_matched.listen(graph_cache_, local_pub, rmw_zenoh_cpp::ZENOH_EVENT_PUBLICATION_MATCHED);

  graph_cache_.parse_put(remote_sub_reliable->liveliness_keyexpr());
  graph_cache_.parse_put(remote_sub_best_effort->liveliness_keyexpr());
  graph_cache_.parse_put(local_pub->liveliness_keyexpr());
  // The matches are reported once and not once per qos setting.
  EXPECT_EQ(pub_matched.changes, std::vector<int32_t>({2}));

  graph_cache_.parse_del(remote_sub_reliable->liveliness_keyexpr());
  graph_cache_.parse_del(remote_sub_best_effort->liveliness_keyexpr());
  EXPECT_EQ(pub_matched.changes, std::vector<int32_t>({2, -1, -1}));
}
