#include "simulation/sentry/course.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::simulation::sentry;

  void roundTrip() {
    Course sim(false);
    CHECK(sim.touring);
    CHECK(!sim.field.free({-8.3, 4.15}));
    CHECK(!sim.field.free({14.1, 0}));
    CHECK(sim.field.free({0, 6.4}));
    bool saw_ramp = false;
    int folds = 0;
    for (int i = 0; i < 2600 && !sim.arrived; ++i) {
      const Phase last = sim.phase;
      sim.advance();
      if (last != sim.phase && sim.phase == Phase::kFolding) {
        ++folds;
        CHECK(sim.velocity().norm() < .1);
        CHECK(std::abs(sim.data()->qvel[5]) < .2);
      }
      if (sim.phase == Phase::kPassage) {
        CHECK(sim.fold() > .96);
      }
      if (i % 25 == 0) {
        CHECK(sim.points.size() > 1000);
        for (const auto& point : sim.points) {
          CHECK(point.allFinite());
        }
      }
      saw_ramp |= sim.data()->qpos[2] > .22;
    }
    std::cout << "t=" << sim.data()->time << " distance=" << sim.travelled
              << " clearance=" << sim.min_gap << " contacts=" << sim.contacts
              << " crossings=" << sim.crossings << " yaw_peak=" << sim.max_rate
              << '\n';
    CHECK(saw_ramp);
    CHECK(sim.arrived);
    CHECK(sim.reached == 5);
    CHECK(folds == 2);
    CHECK(sim.crossings == 2);
    CHECK(sim.contacts == 0);
    CHECK(sim.min_gap > .01 && sim.min_gap < .08);
    CHECK(sim.max_rate > 3);
    CHECK((sim.position() - sim.stops.back()).norm() < .1);
  }

  void lioTrial() {
    Course sim(true);
    for (int i = 0; i < 2400 && !sim.arrived; i++) {
      sim.advance();
      if (i % 5 == 4) {
        CHECK(sim.tracking);
        CHECK(!sim.points.empty());
      }
    }
    std::cout << "LIO t=" << sim.data()->time << " frames=" << sim.estimates
              << " distance=" << sim.travelled << " peak_error=" << sim.worst
              << " contacts=" << sim.contacts << " crossings=" << sim.crossings
              << " clearance=" << sim.min_gap << " reached=" << sim.reached
              << " goal_error=" << (sim.position() - sim.stops.back()).norm()
              << '\n';
    CHECK(sim.arrived);
    CHECK(sim.reached == 5);
    CHECK(sim.crossings == 2);
    CHECK(sim.contacts == 0);
    CHECK(sim.min_gap > .01 && sim.min_gap < .08);
    CHECK(sim.estimates > 350 && sim.worst > 0 && sim.worst < .08);
    CHECK((sim.position() - sim.stops.back()).norm() < .12);
    sim.reset();
    CHECK(sim.estimates == 0 && sim.points.empty());
    for (int i = 0; i < 5; ++i) {
      sim.advance();
    }
    CHECK(sim.tracking && sim.estimates == 1);
  }

  void pointTargets() {
    // 横穿中场和沿西侧南下的起步方向不同于巡航路线，覆盖定位发散反例。
    Course sim(true);
    for (const Point& goal : std::array<Point, 3>{
             {{7., 1.}, {10., -5.9}, {-10., -6.4}}
    }) {
      sim.reset(false);
      CHECK(sim.navigate(goal));
      for (int i = 0; i < 900 && !sim.arrived && !sim.rejected; ++i) {
        sim.advance();
      }
      CHECK(sim.arrived && sim.tracking);
      CHECK((sim.position() - goal).norm() < .12);
      CHECK(sim.contacts == 0 && sim.worst < .08);
    }
  }

  void intervention() {
    Course sim(false);
    for (int i = 0; i < 700 && sim.position().x() < -.06; ++i) {
      sim.advance();
    }
    CHECK(sim.phase == Phase::kPassage);
    sim.cancel();
    for (int i = 0; i < 50; ++i) {
      sim.advance();
    }
    CHECK(sim.route.empty());
    CHECK(sim.velocity().norm() < .01);
    CHECK(sim.fold() > .97);
    CHECK(!sim.navigate({-8.3, 4.15}));
    CHECK(sim.rejected);
    CHECK(sim.navigate({-3, 6.4}));
    for (int i = 0; i < 400 && !sim.arrived; ++i) {
      sim.advance();
    }
    CHECK(sim.arrived);
    CHECK(sim.crossings == 0);
    CHECK(sim.contacts == 0);
    CHECK(sim.fold() < .05);
    sim.reset();
    sim.advance({0, -1});
    CHECK(sim.route.empty() && sim.manual_active && !sim.touring);
    CHECK(sim.velocity().y() < 0);
    sim.reset(false);
    CHECK(sim.travelled == 0 && sim.contacts == 0 && sim.route.empty());
    for (int i = 0; i < 200; ++i) {
      sim.advance({-1.5, 0});
    }
    const double edge = sim.position().x();
    CHECK(edge < -13. && sim.field.free(sim.position()));
    for (int i = 0; i < 100; ++i) {
      sim.advance({1.5, 0});
    }
    CHECK(sim.position().x() > edge + 2.5 && sim.contacts == 0);
  }
}  // namespace
int main(int argc, char** argv) {
  if (argc == 3 && std::string(argv[1]) == "--record") {
    Course sim;
    sim.record(argv[2]);
    for (int i = 0; i < 50; ++i) {
      sim.advance();
    }
    sim.finishRecording();
    return 0;
  }
  pure_nav_test::run("sentry round trip", roundTrip);
  pure_nav_test::run("sentry intervention", intervention);
  pure_nav_test::run("sentry pointlio", lioTrial);
  pure_nav_test::run("sentry point targets", pointTargets);
  return pure_nav_test::summary();
}
