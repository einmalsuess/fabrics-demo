#pragma once

#include <stdexcept>
#include <string>

namespace motion {

class FabricConfigurationError : public std::runtime_error {
 public:
  explicit FabricConfigurationError(const std::string &message) : std::runtime_error(message) {}
};

class FabricEvaluationError : public std::runtime_error {
 public:
  explicit FabricEvaluationError(const std::string &message) : std::runtime_error(message) {}
};

}  // namespace motion
