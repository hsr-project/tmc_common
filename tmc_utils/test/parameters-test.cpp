/*
Copyright (c) 2026 TOYOTA MOTOR CORPORATION
All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted (subject to the limitations in the disclaimer
below) provided that the following conditions are met:
* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.
* Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific
  prior written permission.
NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
*/
#include <gtest/gtest.h>

#include <tmc_utils/parameters.hpp>

namespace tmc_utils {

TEST(GetParameterTest, DeclaredParameter) {
  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  EXPECT_EQ(GetParameter<int64_t>(node, "test_param", 108), 42);
}

TEST(GetParameterTest, DefaultParameter) {
  auto node = rclcpp::Node::make_shared("test");

  EXPECT_EQ(GetParameter<int64_t>(node, "test_param", 108), 108);
}

TEST(GetParameterTest, ParameterWithNamespace) {
  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_ns.test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  EXPECT_EQ(GetParameter<int64_t>(node, "test_ns.test_param", 108), 42);
}

TEST(GetParameterTest, ParameterTypes) {
  rclcpp::NodeOptions options;
  options.parameter_overrides() = {
      rclcpp::Parameter("test_bool", true),
      rclcpp::Parameter("test_int", 42),
      rclcpp::Parameter("test_double", 3.14),
      rclcpp::Parameter("test_string", "hoge"),
      rclcpp::Parameter("test_byte_array", std::vector<uint8_t>({1, 2, 3})),
      rclcpp::Parameter("test_bool_array", std::vector<bool>({true, false})),
      rclcpp::Parameter("test_int_array", std::vector<int64_t>({42, 108})),
      rclcpp::Parameter("test_double_array", std::vector<double>({3.14, 2.72})),
      rclcpp::Parameter("test_string_array", std::vector<std::string>({"hoge", "piyo"}))};
  auto node = rclcpp::Node::make_shared("test", options);

  EXPECT_EQ(GetParameter<bool>(node, "test_bool", false), true);
  EXPECT_EQ(GetParameter<int64_t>(node, "test_int", 108), 42);
  EXPECT_EQ(GetParameter<double>(node, "test_double", 2.72), 3.14);
  EXPECT_EQ(GetParameter<std::string>(node, "test_string", "piyo"), "hoge");
  EXPECT_EQ(GetParameter<std::vector<uint8_t>>(node, "test_byte_array", {}),
            std::vector<uint8_t>({1, 2, 3}));
  EXPECT_EQ(GetParameter<std::vector<bool>>(node, "test_bool_array", {}),
            std::vector<bool>({true, false}));
  EXPECT_EQ(GetParameter<std::vector<int64_t>>(node, "test_int_array", {}),
            std::vector<int64_t>({42, 108}));
  EXPECT_EQ(GetParameter<std::vector<double>>(node, "test_double_array", {}),
            std::vector<double>({3.14, 2.72}));
  EXPECT_EQ(GetParameter<std::vector<std::string>>(node, "test_string_array", {}),
            std::vector<std::string>({"hoge", "piyo"}));
}

TEST(GetParameterTest, InvalidType) {
  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  EXPECT_THROW(GetParameter<double>(node, "test_param", 0.0), rclcpp::exceptions::InvalidParameterTypeException);
}

TEST(GetParameterTest, LifecycleNode) {
  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp_lifecycle::LifecycleNode::make_shared("test", options);

  EXPECT_EQ(GetParameter<int64_t>(node, "test_param", 108), 42);
  EXPECT_EQ(GetParameter<int64_t>(node.get(), "test_param", 108), 42);
}

template<template<class> class Param>
struct ParameterWrapper {
  template<class T>
  using type = Param<T>;
};

template<typename T>
class DynamicParameterTypedTest : public ::testing::Test {
 public:
  using ParamTemplate = T;
};

TYPED_TEST_SUITE_P(DynamicParameterTypedTest);

TYPED_TEST_P(DynamicParameterTypedTest, DeclaredParameter) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  auto dynamic_param = std::make_shared<Param>(node, "test_param", 0);
  EXPECT_EQ(dynamic_param->value(), 42);

  node->set_parameter(rclcpp::Parameter("test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
}

TYPED_TEST_P(DynamicParameterTypedTest, DefaultParameter) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  auto node = rclcpp::Node::make_shared("test");

  auto dynamic_param = std::make_shared<Param>(node, "test_param", 42);
  EXPECT_EQ(dynamic_param->value(), 42);

  node->set_parameter(rclcpp::Parameter("test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
}

TYPED_TEST_P(DynamicParameterTypedTest, ParameterWithNamespace) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_ns.test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  auto dynamic_param = std::make_shared<Param>(node, "test_ns.test_param", 0);
  EXPECT_EQ(dynamic_param->value(), 42);

  node->set_parameter(rclcpp::Parameter("test_ns.test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
}

TYPED_TEST_P(DynamicParameterTypedTest, MultipleParameters) {
  using ParamInt = typename TestFixture::ParamTemplate::template type<int64_t>;
  using ParamDouble = typename TestFixture::ParamTemplate::template type<double>;

  auto node = rclcpp::Node::make_shared("test");

  auto dynamic_param1 = std::make_shared<ParamInt>(node, "test_param1", 42);
  auto dynamic_param2 = std::make_shared<ParamDouble>(node, "test_param2", 3.14);

  EXPECT_EQ(dynamic_param1->value(), 42);
  EXPECT_EQ(dynamic_param2->value(), 3.14);

  node->set_parameter(rclcpp::Parameter("test_param1", 108));
  node->set_parameter(rclcpp::Parameter("test_param2", 2.72));

  EXPECT_EQ(dynamic_param1->value(), 108);
  EXPECT_EQ(dynamic_param2->value(), 2.72);
}

TYPED_TEST_P(DynamicParameterTypedTest, InvalidType) {
  using Param = typename TestFixture::ParamTemplate::template type<double>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  EXPECT_THROW(std::make_shared<Param>(node, "test_param", 0.0), rclcpp::exceptions::InvalidParameterTypeException);
}

TYPED_TEST_P(DynamicParameterTypedTest, NodeRawPointer) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  auto dynamic_param = std::make_shared<Param>(node.get(), "test_param", 0);
  EXPECT_EQ(dynamic_param->value(), 42);

  node->set_parameter(rclcpp::Parameter("test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
}

TYPED_TEST_P(DynamicParameterTypedTest, LifeCycleNodeSharedPtr) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp_lifecycle::LifecycleNode::make_shared("test", options);

  auto dynamic_param = std::make_shared<Param>(node, "test_param", 0);
  EXPECT_EQ(dynamic_param->value(), 42);

  node->set_parameter(rclcpp::Parameter("test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
}

TYPED_TEST_P(DynamicParameterTypedTest, LifeCycleNodeRawPointer) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp_lifecycle::LifecycleNode::make_shared("test", options);

  auto dynamic_param = std::make_shared<Param>(node.get(), "test_param", 0);
  EXPECT_EQ(dynamic_param->value(), 42);

  node->set_parameter(rclcpp::Parameter("test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
}

TYPED_TEST_P(DynamicParameterTypedTest, UpdateCallback) {
  using Param = typename TestFixture::ParamTemplate::template type<int64_t>;

  rclcpp::NodeOptions options;
  options.parameter_overrides() = {rclcpp::Parameter("test_param", 42)};
  auto node = rclcpp::Node::make_shared("test", options);

  int64_t callback_value = 0;
  auto callback = [&callback_value](const int64_t& new_value) {
    callback_value = new_value;
  };

  auto dynamic_param = std::make_shared<Param>(node, "test_param", 0, callback);
  EXPECT_EQ(dynamic_param->value(), 42);
  EXPECT_EQ(callback_value, 42);

  node->set_parameter(rclcpp::Parameter("test_param", 108));
  EXPECT_EQ(dynamic_param->value(), 108);
  EXPECT_EQ(callback_value, 108);
}

REGISTER_TYPED_TEST_SUITE_P(DynamicParameterTypedTest,
                            DeclaredParameter,
                            DefaultParameter,
                            ParameterWithNamespace,
                            MultipleParameters,
                            InvalidType,
                            NodeRawPointer,
                            LifeCycleNodeSharedPtr,
                            LifeCycleNodeRawPointer,
                            UpdateCallback);

using ParameterTypes = ::testing::Types<
    ParameterWrapper<DynamicParameter>,
    ParameterWrapper<AtomicDynamicParameter>>;

INSTANTIATE_TYPED_TEST_SUITE_P(DynamicParameterTest, DynamicParameterTypedTest, ParameterTypes);

}  // namespace tmc_utils

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
