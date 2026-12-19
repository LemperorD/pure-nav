#include "frame_timeline.hpp"

#include <iostream>

int main() {
  const std::string header = "# UnifiedAutoAim frame_info v4\n";
  const std::string first = "0 0 100 1 nan\n";
  std::istringstream valid(header + "# columns\n" + first
                           + "1 0.01 100.01 0\n2 0.04 100.05 1\n");
  const auto times = pure::replay::readTimeline(valid);
  if (times.size() != 3 || times[0].elapsed != 0 || times[1].accepted
      || !times[2].accepted || std::abs(times[2].elapsed - .05) > 1e-9) {
    return 1;
  }
  for (const auto& bad :
       {first, header, header + first + first, header + first + "2 1 101 1",
        header + first + "1 0 100 1", header + first + "1 1 102 1",
        header + first + "1 1 101 2"}) {
    std::istringstream input(bad);
    try {
      pure::replay::readTimeline(input);
      std::cerr << "accepted invalid input: " << bad << '\n';
      return 1;
    } catch (const std::runtime_error&) {
    }
  }
  return 0;
}
