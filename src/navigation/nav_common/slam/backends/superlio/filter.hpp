#pragma once
#include "slam/filter.hpp"
namespace pure::slam::superlio {
std::unique_ptr<detail::Filter> makeFilter();
}
