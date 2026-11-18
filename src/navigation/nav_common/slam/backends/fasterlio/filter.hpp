#pragma once
#include "slam/filter.hpp"
namespace pure::slam::fasterlio {
std::unique_ptr<detail::Filter> makeFilter();
}
