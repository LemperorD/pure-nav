#pragma once
#include "common/parameters.hpp"
namespace pure::slam::pointlio {
Config loadParameters(Config common, const YAML::Node& profile);
}
