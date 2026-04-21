/// Copyright (C) 2023 Toyota Motor Corporation
#ifndef TMC_UTILS_PARAMETERS_HPP_
#define TMC_UTILS_PARAMETERS_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace tmc_utils {

template <typename NodeType, typename ParameterType>
auto GetParameter(NodeType* node, const std::string& name, const ParameterType& default_value) {
  if (node->has_parameter(name)) {
    return node->get_parameter(name).template get_value<ParameterType>();
  } else {
    return node->template declare_parameter<ParameterType>(name, default_value);
  }
}

template <typename ParameterType>
auto GetParameter(rclcpp::Node* node, const std::string& name, const ParameterType& default_value) {
  return GetParameter<rclcpp::Node, ParameterType>(node, name, default_value);
}

template <typename ParameterType>
auto GetParameter(rclcpp::Node::SharedPtr node, const std::string& name, const ParameterType& default_value) {
  return GetParameter<rclcpp::Node, ParameterType>(node.get(), name, default_value);
}

template <typename ParameterType>
auto GetParameter(rclcpp_lifecycle::LifecycleNode* node, const std::string& name, const ParameterType& default_value) {
  return GetParameter<rclcpp_lifecycle::LifecycleNode, ParameterType>(node, name, default_value);
}

template <typename ParameterType>
auto GetParameter(rclcpp_lifecycle::LifecycleNode::SharedPtr node,
                  const std::string& name,
                  const ParameterType& default_value) {
  return GetParameter<rclcpp_lifecycle::LifecycleNode, ParameterType>(node.get(), name, default_value);
}


template<typename ParameterType>
class DynamicParameter {
 public:
  using Ptr = std::shared_ptr<DynamicParameter>;
  using UpdateCallback = std::function<void(const ParameterType&)>;

  DynamicParameter(rclcpp::Node* node,
                   const std::string& parameter_name,
                   const ParameterType& default_value,
                   UpdateCallback callback = nullptr) : name_(parameter_name), callback_(callback) {
    value_ = GetParameter<ParameterType>(node, parameter_name, default_value);
    if (callback_) {
      callback_(value_);
    }
    handle_ = node->add_on_set_parameters_callback(
        std::bind(&DynamicParameter<ParameterType>::SetParameterCallback, this, std::placeholders::_1));
  }

  DynamicParameter(const rclcpp::Node::SharedPtr& node,
                   const std::string& parameter_name,
                   const ParameterType& default_value,
                   UpdateCallback callback = nullptr)
      : DynamicParameter(node.get(), parameter_name, default_value, callback) {}

  DynamicParameter(rclcpp_lifecycle::LifecycleNode* node,
                   const std::string& parameter_name,
                   const ParameterType& default_value,
                   UpdateCallback callback = nullptr) : name_(parameter_name), callback_(callback) {
    value_ = GetParameter<ParameterType>(node, parameter_name, default_value);
    if (callback_) {
      callback_(value_);
    }
    handle_ = node->add_on_set_parameters_callback(
        std::bind(&DynamicParameter<ParameterType>::SetParameterCallback, this, std::placeholders::_1));
  }

  DynamicParameter(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
                   const std::string& parameter_name,
                   const ParameterType& default_value,
                   UpdateCallback callback = nullptr)
      : DynamicParameter(node.get(), parameter_name, default_value, callback) {}

  ParameterType value() const { std::lock_guard<std::mutex> lock(mutex_); return value_; }

  rcl_interfaces::msg::SetParametersResult SetParameterCallback(const std::vector<rclcpp::Parameter>& params) {
    for (const auto& param : params) {
      if (param.get_name() == name_) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          value_ = param.get_value<ParameterType>();
        }
        if (callback_) {
          callback_(value_);
        }
        break;
      }
    }
    // パラメータ更新のコールバックはchainで呼ばれるが，falseを返すと打ち切られるので必ずtrueを返す
    auto result = rcl_interfaces::msg::SetParametersResult();
    result.successful = true;
    return result;
  }

 private:
  ParameterType value_;
  std::string name_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr handle_;
  mutable std::mutex mutex_;
  UpdateCallback callback_;
};


template<typename ParameterType>
class AtomicDynamicParameter {
 public:
  static_assert(std::is_arithmetic<ParameterType>::value, "AtomicDynamicParameter only supports arithmetic types.");

  using Ptr = std::shared_ptr<AtomicDynamicParameter>;
  using UpdateCallback = std::function<void(const ParameterType&)>;

  AtomicDynamicParameter(rclcpp::Node* node,
                         const std::string& name,
                         const ParameterType& default_value,
                         UpdateCallback callback = nullptr) : name_(name), callback_(callback) {
    value_.store(GetParameter<ParameterType>(node, name, default_value), std::memory_order_relaxed);
    if (callback_) {
      callback_(value());
    }
    callback_handle_ = node->add_on_set_parameters_callback(
        std::bind(&AtomicDynamicParameter::callback, this, std::placeholders::_1));
  }

  AtomicDynamicParameter(const rclcpp::Node::SharedPtr& node,
                         const std::string& name,
                         const ParameterType& default_value,
                         UpdateCallback callback = nullptr)
      : AtomicDynamicParameter(node.get(), name, default_value, callback) {}

  AtomicDynamicParameter(rclcpp_lifecycle::LifecycleNode* node,
                         const std::string& name,
                         const ParameterType& default_value,
                         UpdateCallback callback = nullptr) : name_(name), callback_(callback) {
    value_.store(GetParameter<ParameterType>(node, name, default_value), std::memory_order_relaxed);
    if (callback_) {
      callback_(value());
    }
    callback_handle_ = node->add_on_set_parameters_callback(
        std::bind(&AtomicDynamicParameter::callback, this, std::placeholders::_1));
  }

  AtomicDynamicParameter(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
                         const std::string& name,
                         const ParameterType& default_value,
                         UpdateCallback callback = nullptr)
      : AtomicDynamicParameter(node.get(), name, default_value, callback) {}

  ParameterType value() const { return value_.load(std::memory_order_relaxed); }

 private:
  rcl_interfaces::msg::SetParametersResult callback(const std::vector<rclcpp::Parameter> & params) {
    for (const auto & param : params) {
      if (param.get_name() == name_) {
        const auto new_value = param.get_value<ParameterType>();
        value_.store(new_value, std::memory_order_relaxed);
        if (callback_) {
          callback_(new_value);
        }
        break;
      }
    }

    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
  }

  std::string name_;
  std::atomic<ParameterType> value_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;
  UpdateCallback callback_;
};

}  // namespace tmc_utils
#endif  // TMC_UTILS_PARAMETERS_HPP_
