#pragma once
#include "common/filter.hpp"
namespace pure::slam::fasterlio {
std::unique_ptr<detail::Filter> makeFilter();
}
