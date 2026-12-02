#pragma once
#include "slam/parameters.hpp"
namespace pure::slam::fasterlio {
Config loadParameters(Config common, const YAML::Node& profile);
}
