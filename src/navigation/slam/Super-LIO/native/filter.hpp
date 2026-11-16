#pragma once
#include "common/filter.hpp"
namespace pure::slam::superlio {
std::unique_ptr<detail::Filter> makeFilter();
}
