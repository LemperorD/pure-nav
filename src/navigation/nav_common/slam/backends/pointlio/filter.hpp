#pragma once
#include "slam/filter.hpp"
namespace pure::slam::pointlio {
std::unique_ptr<detail::Filter> makeFilter();
}
