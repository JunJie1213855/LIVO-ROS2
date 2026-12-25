/*
This file is part of Instant-LIVO

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

// Numeric-tolerant ROS 2 parameter helpers.
//
// ROS 1 param() silently converted between int/double. In ROS 2 a YAML entry
// such as "img_point_cov: 100" becomes an INTEGER parameter and
// get_value<double>() would throw. Instant-LIVO reads several numeric
// parameters as double although the shipped YAMLs may provide integers, so
// these helpers accept either integer or double values (and integer or double
// arrays) while falling back to declare_parameter for absent parameters.

#ifndef INSTANT_LIVO_PARAM_COMPAT_H
#define INSTANT_LIVO_PARAM_COMPAT_H

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace instant_livo
{
inline double GetOrDeclareDoubleParameter(const rclcpp::Node::SharedPtr &node, const std::string &name, double default_value)
{
  if (!node->has_parameter(name))
    return node->declare_parameter<double>(name, default_value);
  const rclcpp::Parameter parameter = node->get_parameter(name);
  switch (parameter.get_type())
  {
    case rclcpp::PARAMETER_DOUBLE:
      return parameter.as_double();
    case rclcpp::PARAMETER_INTEGER:
      return static_cast<double>(parameter.as_int());
    default:
      throw rclcpp::exceptions::InvalidParameterTypeException(name, "expected DOUBLE, got " + rclcpp::to_string(parameter.get_type()));
  }
}

inline std::vector<double> GetOrDeclareDoubleVectorParameter(const rclcpp::Node::SharedPtr &node, const std::string &name,
                                                             const std::vector<double> &default_value)
{
  if (!node->has_parameter(name))
    return node->declare_parameter<std::vector<double>>(name, default_value);
  const rclcpp::Parameter parameter = node->get_parameter(name);
  switch (parameter.get_type())
  {
    case rclcpp::PARAMETER_DOUBLE_ARRAY:
      return parameter.as_double_array();
    case rclcpp::PARAMETER_INTEGER_ARRAY:
    {
      std::vector<double> converted;
      for (const int64_t value : parameter.as_integer_array()) converted.push_back(static_cast<double>(value));
      return converted;
    }
    default:
      throw rclcpp::exceptions::InvalidParameterTypeException(name, "expected DOUBLE_ARRAY, got " + rclcpp::to_string(parameter.get_type()));
  }
}
}  // namespace instant_livo

#endif  // INSTANT_LIVO_PARAM_COMPAT_H
