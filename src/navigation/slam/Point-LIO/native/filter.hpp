#pragma once
#include "common/filter.hpp"
namespace pure::slam::pointlio {
std::unique_ptr<detail::Filter> makeFilter();
}
