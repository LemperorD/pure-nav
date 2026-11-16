#pragma once
#include "common/parameters.hpp"
namespace pure::slam::superlio {
Config loadParameters(Config common, const YAML::Node& profile);
}
