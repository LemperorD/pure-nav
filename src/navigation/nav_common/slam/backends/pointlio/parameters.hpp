#pragma once
#include "slam/parameters.hpp"
namespace pure::slam::pointlio {
Config loadParameters(Config common, const YAML::Node& profile);
}
