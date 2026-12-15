// Copyright 2026 Real-Time Innovations, Inc. (RTI)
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

#include <cstdlib>
#include <cstdint>
#include <optional>
#include <string>

#include "test_utils.hpp"

#include "gtest/gtest.h"

#include "rcutils/allocator.h"
#include "rcutils/env.h"
#include "rcutils/error_handling.h"
#include "rcutils/strdup.h"
#include "rmw/rmw.h"
#include "rmw_connextdds/static_config.hpp"

#include <dds/dds.hpp>
#include <rti/rti.hpp>

class MonitoringDomain : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * value = std::getenv("ROS_DOMAIN_ID");
    if (value != nullptr) {
      ros_domain = value;
    }
    value = std::getenv("RMW_CONNEXT_MONITORING_DOMAIN_ID");
    if (value != nullptr) {
      monitoring_domain = value;
    }
    ASSERT_TRUE(rcutils_set_env("ROS_DOMAIN_ID", nullptr));
    ASSERT_TRUE(rcutils_set_env("RMW_CONNEXT_MONITORING_DOMAIN_ID", nullptr));
  }

  void TearDown() override
  {
    EXPECT_TRUE(rcutils_set_env("ROS_DOMAIN_ID", ros_domain ? ros_domain->c_str() : nullptr));
    EXPECT_TRUE(rcutils_set_env(
      "RMW_CONNEXT_MONITORING_DOMAIN_ID",
      monitoring_domain ? monitoring_domain->c_str() : nullptr));
  }

  std::optional<std::string> ros_domain;
  std::optional<std::string> monitoring_domain;
};

TEST_F(MonitoringDomain, overrides_factory_profile_and_discovers_monitoring_participant)
{
  ASSERT_TRUE(rcutils_set_env("NDDS_QOS_PROFILES", "file://" MONITORING_QOS_FILE));

  // Load the XML profiles before rmw_init reads and updates the participant factory QoS.
  dds::core::QosProvider::Default().extensions().reload_profiles();

  // Set the monitoring domain ID for the test, this will get picked up when
  // we create the ROS participant
  ASSERT_TRUE(rcutils_set_env("RMW_CONNEXT_MONITORING_DOMAIN_ID", "232"));

  auto options = rmw_get_zero_initialized_init_options();
  ASSERT_EQ(RMW_RET_OK, rmw_init_options_init(&options, rcutils_get_default_allocator()));
  options.domain_id = 232;
  options.enclave = rcutils_strdup("/", rcutils_get_default_allocator());
  ASSERT_NE(nullptr, options.enclave);
  auto context = rmw_get_zero_initialized_context();
  ASSERT_EQ(RMW_RET_OK, rmw_init(&options, &context)) << rcutils_get_error_string().str;

  // Create a ROS node for the test
  auto node = rmw_create_node(&context, "monitoring_test", "/");
  ASSERT_NE(nullptr, node) << rcutils_get_error_string().str;

  // Retrieve the participant factory QoS to verify the monitoring domain settings
  const auto qos = dds::domain::DomainParticipant::participant_factory_qos();
  const auto & monitoring = qos.policy<rti::core::policy::Monitoring>();
  EXPECT_EQ(232, monitoring.distribution_settings().dedicated_participant().domain_id());
#ifdef RTI_WIN32
  EXPECT_FALSE(monitoring.enable());
#else
  EXPECT_TRUE(monitoring.enable());
#endif

#ifndef RTI_WIN32
  {
    auto ros_participant = rti::domain::find_participant_by_name("ros_monitoring_test");
    ASSERT_NE(dds::core::null, ros_participant);
    const auto monitoring_participant_discovered = [&] {
        for (const auto & handle : dds::domain::discovered_participants(ros_participant)) {
          const auto data = dds::domain::discovered_participant_data(ros_participant, handle);
          const auto name = data.extensions().participant_name().name();
          if (name.has_value() && name.value() == "monitoring_domain_test") {
            return true;
          }
        }
        return false;
      };
    const bool discovered = rmw_connextdds::test::wait_for(monitoring_participant_discovered);
    EXPECT_TRUE(discovered) << "ROS participant did not discover the monitoring participant";
  }
#endif

  EXPECT_EQ(RMW_RET_OK, rmw_destroy_node(node));
  EXPECT_EQ(RMW_RET_OK, rmw_shutdown(&context));
  EXPECT_EQ(RMW_RET_OK, rmw_context_fini(&context));
  EXPECT_EQ(RMW_RET_OK, rmw_init_options_fini(&options));
  EXPECT_TRUE(rcutils_set_env("RMW_CONNEXT_MONITORING_DOMAIN_ID", nullptr));
  EXPECT_TRUE(rcutils_set_env("NDDS_QOS_PROFILES", nullptr));
}

TEST_F(MonitoringDomain, avoids_ros_domain_collisions)
{
  const auto qos = dds::domain::DomainParticipant::participant_factory_qos();
  const auto default_domain = qos.policy<rti::core::policy::Monitoring>()
    .distribution_settings().dedicated_participant().domain_id();
  const auto default_domain_env = std::to_string(default_domain);

  struct TestCase
  {
    const char * monitoring_domain;
    size_t ros_domain;
    const char * ros_domain_env;
    int32_t expected_domain;
  };
  const TestCase cases[] = {
    {nullptr, RMW_DEFAULT_DOMAIN_ID, nullptr,
      default_domain == RMW_CONNEXT_DEFAULT_DOMAIN ? default_domain + 1 : default_domain},
    {nullptr, static_cast<size_t>(default_domain), nullptr, default_domain + 1},
    {nullptr, static_cast<size_t>(default_domain), "0", default_domain + 1},
    {nullptr, static_cast<size_t>(default_domain + 1), default_domain_env.c_str(), default_domain},
    {"232", 232, nullptr, 232},
    {"232", 231, "232", 232},
    {"232", static_cast<size_t>(default_domain), nullptr, 232},
    {nullptr, static_cast<size_t>(default_domain + 1), "invalid", default_domain},
  };
  for (const auto & test_case : cases) {
    SCOPED_TRACE(
      std::string("monitoring=") +
      (test_case.monitoring_domain ? test_case.monitoring_domain : "<unset>") +
      ", ROS domain=" + std::to_string(test_case.ros_domain) +
      ", ROS_DOMAIN_ID=" + (test_case.ros_domain_env ? test_case.ros_domain_env : "<unset>"));
    ASSERT_TRUE(rcutils_set_env("RMW_CONNEXT_MONITORING_DOMAIN_ID", test_case.monitoring_domain));
    ASSERT_TRUE(rcutils_set_env("ROS_DOMAIN_ID", test_case.ros_domain_env));
    auto options = rmw_get_zero_initialized_init_options();
    ASSERT_EQ(RMW_RET_OK, rmw_init_options_init(&options, rcutils_get_default_allocator()));
    options.domain_id = test_case.ros_domain;
    options.enclave = rcutils_strdup("/", rcutils_get_default_allocator());
    ASSERT_NE(nullptr, options.enclave);
    auto context = rmw_get_zero_initialized_context();
    ASSERT_EQ(RMW_RET_OK, rmw_init(&options, &context)) << rcutils_get_error_string().str;
    const auto current_qos = dds::domain::DomainParticipant::participant_factory_qos();
    EXPECT_EQ(
      test_case.expected_domain,
      current_qos.policy<rti::core::policy::Monitoring>()
      .distribution_settings().dedicated_participant().domain_id());
    EXPECT_EQ(RMW_RET_OK, rmw_shutdown(&context));
    EXPECT_EQ(RMW_RET_OK, rmw_context_fini(&context));
    EXPECT_EQ(RMW_RET_OK, rmw_init_options_fini(&options));
  }
}

TEST_F(MonitoringDomain, rejects_invalid_values)
{
  for (const char * value : {"-1", "101x", "2147483647", "2147483648"}) {
    ASSERT_TRUE(rcutils_set_env("RMW_CONNEXT_MONITORING_DOMAIN_ID", value));
    auto options = rmw_get_zero_initialized_init_options();
    ASSERT_EQ(RMW_RET_OK, rmw_init_options_init(&options, rcutils_get_default_allocator()));
    options.enclave = rcutils_strdup("/", rcutils_get_default_allocator());
    ASSERT_NE(nullptr, options.enclave);
    auto context = rmw_get_zero_initialized_context();
    EXPECT_NE(RMW_RET_OK, rmw_init(&options, &context)) << value;
    rcutils_reset_error();
    EXPECT_EQ(RMW_RET_OK, rmw_init_options_fini(&options));
  }
}
