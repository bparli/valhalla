#include "gurka.h"
#include "test.h"

#include <gtest/gtest.h>

using namespace valhalla;

namespace {

// Main Street runs straight through a "city" (B to C, 3 km); Ring Road goes around it,
// 14 km against Main Street's 5. Density is a tile-build statistic (road km per km^2 within
// 2 km), and a map this small can't produce a real metro, so after the build every edge is
// set to density 0 except Main Street's city stretch, which gets 14 -- what a metro core
// reads in the production tiles.
//
// Both roads are premier scenic byways, so the same map can show how the penalty composes
// with the scenic discount (the last test). Neither scenic flag matters to the other tests:
// scenic costing is only on when prefer_scenic_roads is.
const std::string kMap = R"(
    D---------E
    |         |
    |         |
    |         |
    |         |
    |         |
    |         |
    |         |
    |         |
    |         |
    A-B-----C-H
)";

constexpr double kGridSize = 500;
constexpr uint32_t kCityDensity = 14;

const gurka::ways kWays = {
    {"AB", {{"highway", "primary"}, {"name", "Main Street"}, {"maxspeed", "60"}}},
    {"BC", {{"highway", "primary"}, {"name", "Main Street"}, {"maxspeed", "60"}}},
    {"CH", {{"highway", "primary"}, {"name", "Main Street"}, {"maxspeed", "60"}}},
    {"ADEH", {{"highway", "primary"}, {"name", "Ring Road"}, {"maxspeed", "60"}}},
};

gurka::relations make_relations() {
  auto byway = [](const std::string& way) {
    return gurka::relation{{{gurka::way_member, way, ""}},
                           {{"type", "route"},
                            {"route", "road"},
                            {"network", "US:Scenic"},
                            {"scenic_tier", "3"}}};
  };
  return {byway("AB"), byway("BC"), byway("CH"), byway("ADEH")};
}

gurka::map city_map;

std::vector<std::string> names(const valhalla::Api& result) {
  std::vector<std::string> out;
  for (const auto& edge : result.trip().routes(0).legs(0).node()) {
    if (!edge.has_edge())
      continue;
    const auto& name = edge.edge().name(0).value();
    if (out.empty() || out.back() != name)
      out.push_back(name);
  }
  return out;
}

valhalla::Api route(const std::unordered_map<std::string, std::string>& options = {}) {
  return gurka::do_action(valhalla::Options::route, city_map, {"A", "H"}, "auto", options);
}

} // namespace

class AvoidCities : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    const auto layout = gurka::detail::map_to_coordinates(kMap, kGridSize);
    city_map =
        gurka::buildtiles(layout, kWays, {}, make_relations(), "test/data/gurka_avoid_cities");

    auto reader = test::make_clean_graphreader(city_map.config.get_child("mjolnir"));
    const auto bc = std::get<0>(gurka::findEdgeByNodes(*reader, layout, "B", "C"));
    const auto cb = std::get<0>(gurka::findEdgeByNodes(*reader, layout, "C", "B"));
    test::customize_edges(city_map.config, [&](const baldr::GraphId& id, baldr::DirectedEdge& e) {
      e.set_density(id == bc || id == cb ? kCityDensity : 0);
    });
  }
};

// The fixture has to hold, or every routing assertion below passes or fails for the wrong
// reason: the city stretch is dense, the ring is not, and both are scenic.
TEST_F(AvoidCities, FixtureIsDenseOnlyInTheCity) {
  auto reader = test::make_clean_graphreader(city_map.config.get_child("mjolnir"));
  const auto city = std::get<1>(gurka::findEdgeByNodes(*reader, city_map.nodes, "B", "C"));
  const auto ring = std::get<1>(gurka::findEdge(*reader, city_map.nodes, "Ring Road", "H"));
  ASSERT_NE(city, nullptr);
  ASSERT_NE(ring, nullptr);
  EXPECT_EQ(city->density(), kCityDensity);
  EXPECT_EQ(ring->density(), 0u);
  EXPECT_EQ(city->scenic_tier(), 3u);
  EXPECT_EQ(ring->scenic_tier(), 3u);
}

TEST_F(AvoidCities, OffGoesThroughTheCity) {
  EXPECT_EQ(names(route()), std::vector<std::string>{"Main Street"});
}

TEST_F(AvoidCities, ZeroStrengthIsOff) {
  const auto off = route();
  const auto zero = route({{"/costing_options/auto/urban_avoidance", "0"}});
  EXPECT_EQ(names(zero), names(off));
  EXPECT_EQ(zero.directions().routes(0).legs(0).shape(),
            off.directions().routes(0).legs(0).shape());
}

// The server's time-costing strength. 14 km around beats 5 km with 3 of them in a core.
TEST_F(AvoidCities, GoesAroundTheCity) {
  EXPECT_EQ(names(route({{"/costing_options/auto/urban_avoidance", "2"}})),
            std::vector<std::string>{"Ring Road"});
}

// Strength scales the penalty: a token amount does not justify a 9 km detour.
TEST_F(AvoidCities, WeakStrengthKeepsTheShortRoute) {
  EXPECT_EQ(names(route({{"/costing_options/auto/urban_avoidance", "0.1"}})),
            std::vector<std::string>{"Main Street"});
}

// The time the route reports is real driving time; the penalty only steers.
TEST_F(AvoidCities, ReportedTimeIsUnpenalized) {
  const auto ring_only = gurka::do_action(valhalla::Options::route, city_map, {"A", "D", "H"},
                                          "auto");
  const auto avoided = route({{"/costing_options/auto/urban_avoidance", "2"}});
  double ring_time = 0;
  for (const auto& leg : ring_only.directions().routes(0).legs())
    ring_time += leg.summary().time();
  EXPECT_NEAR(avoided.directions().routes(0).legs(0).summary().time(), ring_time, 1.0);
}

// Like every ranged costing option, a value outside [0,4] falls back to the default (off)
// with a warning rather than being clamped or rejected.
TEST_F(AvoidCities, OutOfRangeStrengthFallsBackToOff) {
  for (const auto* value : {"50", "-1"}) {
    const auto result = route({{"/costing_options/auto/urban_avoidance", value}});
    EXPECT_EQ(names(result), std::vector<std::string>{"Main Street"}) << value;
    EXPECT_GT(result.info().warnings_size(), 0) << value;
  }
}

// The design decision that matters most. Under scenic (length) costing both roads are premier
// byways, discounted to 5% of their length. Without the option, Main Street wins: it is the
// shorter byway. With it, the city stretch pays its surcharge on what it costs *before* the
// discount, so the route goes around. Multiplying the discounted cost instead would shrink the
// surcharge to 5% as well -- Main Street would cost 0.05 x (5 + 1.2 x 3 x 1.2) = 0.48 against
// the ring's 0.05 x 14 x 0.85 = 0.60, and the route would stay in the city.
TEST_F(AvoidCities, ScenicDiscountDoesNotShrinkThePenalty) {
  EXPECT_EQ(names(route({{"/costing_options/auto/prefer_scenic_roads", "1"}})),
            std::vector<std::string>{"Main Street"});
  EXPECT_EQ(names(route({{"/costing_options/auto/prefer_scenic_roads", "1"},
                         {"/costing_options/auto/urban_avoidance", "1"}})),
            std::vector<std::string>{"Ring Road"});
}
