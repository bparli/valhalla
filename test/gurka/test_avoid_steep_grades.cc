#include "baldr/rapidjson_utils.h"
#include "gurka.h"
#include "mjolnir/elevationbuilder.h"
#include "mjolnir/util.h"
#include "sif/costfactory.h"
#include "test.h"
#include "worker.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

using namespace valhalla;

namespace {

// Pass Road runs straight from A to C (8 km); Valley Road goes around through D and E
// (11 km, about 40% longer). D and E are bends in one valley edge, not junctions. A map this small has no elevation, so after the build the pass's
// edges are given a steep weighted grade -- climbing from A to C, descending from C to A --
// and every other edge stays flat (bin 6).
//
// Pass Road is also a premier scenic byway and very curvy, so the same map shows the design
// decision that matters most: a steep grade outweighs the scenic and curvy preferences.
const std::string kMap = R"(
    A-------B-------C
    |               |
    |               |
    D---------------E
)";

constexpr double kGridSize = 500;
// weighted_grade bins: 6 is flat; 10 is ~5.8-7.5 % up, 2 the same down; 8 is ~2.5-4.2 % up.
constexpr uint32_t kSteepUp = 10;
constexpr uint32_t kSteepDown = 2;
constexpr uint32_t kGentleUp = 8;
constexpr uint32_t kGentleDown = 4;
constexpr uint32_t kVeryCurvy = 15;

const gurka::ways kWays = {
    {"AB", {{"highway", "primary"}, {"name", "Pass Road"}, {"maxspeed", "60"}}},
    {"BC", {{"highway", "primary"}, {"name", "Pass Road"}, {"maxspeed", "60"}}},
    {"ADEC", {{"highway", "primary"}, {"name", "Valley Road"}, {"maxspeed", "60"}}},
};

// The same map with a slow valley road (maxspeed 14): about 5.9x the pass's driving time.
const gurka::ways kSlowValleyWays = {
    {"AB", {{"highway", "primary"}, {"name", "Pass Road"}, {"maxspeed", "60"}}},
    {"BC", {{"highway", "primary"}, {"name", "Pass Road"}, {"maxspeed", "60"}}},
    {"ADEC", {{"highway", "primary"}, {"name", "Valley Road"}, {"maxspeed", "14"}}},
};

gurka::relations make_relations() {
  auto byway = [](const std::string& way) {
    return gurka::relation{{{gurka::way_member, way, ""}},
                           {{"type", "route"},
                            {"route", "road"},
                            {"network", "US:Scenic"},
                            {"scenic_tier", "3"}}};
  };
  return {byway("AB"), byway("BC")};
}

gurka::map steep_map;
gurka::map gentle_map;
gurka::map slow_valley_map;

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

valhalla::Api route(const gurka::map& map,
                    const std::vector<std::string>& waypoints,
                    const std::unordered_map<std::string, std::string>& options = {}) {
  return gurka::do_action(valhalla::Options::route, map, waypoints, "auto", options);
}

const std::vector<std::string> kPass{"Pass Road"};

// Strengths the "option on" tests run at: 1 is the smallest at which every charged bin's
// surcharge reaches 1 (a steep edge outweighs any scenic or curvy discount), and 2 is what
// road-sorties sends for Avoid Steep Grades (GRADE_AVOIDANCE_EVAL.md).
const std::vector<std::string> kOnStrengths{"1", "2"};
constexpr char kGradeAvoidance[] = "/costing_options/auto/grade_avoidance";
const std::vector<std::string> kValley{"Valley Road"};

// Builds the map and sets the pass's grades (up from A to C) and curvature.
gurka::map build(const std::string& dir,
                 uint32_t up,
                 uint32_t down,
                 const gurka::ways& ways = kWays) {
  const auto layout = gurka::detail::map_to_coordinates(kMap, kGridSize);
  auto map = gurka::buildtiles(layout, ways, {}, make_relations(), dir);
  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  std::unordered_map<uint64_t, uint32_t> grade;
  for (const auto& [from, to, bin] : std::vector<std::tuple<std::string, std::string, uint32_t>>{
           {"A", "B", up}, {"B", "C", up}, {"C", "B", down}, {"B", "A", down}}) {
    grade[std::get<0>(gurka::findEdgeByNodes(*reader, layout, from, to)).value] = bin;
  }
  test::customize_edges(map.config, [&](const baldr::GraphId& id, baldr::DirectedEdge& e) {
    auto it = grade.find(id.value);
    e.set_weighted_grade(it == grade.end() ? 6 : it->second);
    if (it != grade.end())
      e.set_curvature(kVeryCurvy);
  });
  return map;
}

} // namespace

class AvoidSteepGrades : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    steep_map = build("test/data/gurka_avoid_steep_grades", kSteepUp, kSteepDown);
    gentle_map = build("test/data/gurka_avoid_steep_grades_gentle", kGentleUp, kGentleDown);
    slow_valley_map =
        build("test/data/gurka_avoid_steep_grades_slow", kSteepUp, kSteepDown, kSlowValleyWays);
  }
};

// The fixture has to hold, or every routing assertion below passes or fails for the wrong
// reason: the pass climbs one way and descends the other, the valley is flat.
TEST_F(AvoidSteepGrades, FixtureGradesAreDirectional) {
  auto reader = test::make_clean_graphreader(steep_map.config.get_child("mjolnir"));
  const auto up = std::get<1>(gurka::findEdgeByNodes(*reader, steep_map.nodes, "A", "B"));
  const auto down = std::get<1>(gurka::findEdgeByNodes(*reader, steep_map.nodes, "B", "A"));
  const auto valley = std::get<1>(gurka::findEdge(*reader, steep_map.nodes, "Valley Road", "C"));
  ASSERT_NE(up, nullptr);
  ASSERT_NE(down, nullptr);
  ASSERT_NE(valley, nullptr);
  EXPECT_EQ(up->weighted_grade(), kSteepUp);
  EXPECT_EQ(down->weighted_grade(), kSteepDown);
  EXPECT_EQ(valley->weighted_grade(), 6u);
  EXPECT_EQ(up->scenic_tier(), 3u);
  EXPECT_EQ(valley->scenic_tier(), 0u);
}

TEST_F(AvoidSteepGrades, OffTakesThePass) {
  EXPECT_EQ(names(route(steep_map, {"A", "C"})), kPass);
  EXPECT_EQ(names(route(steep_map, {"C", "A"})), kPass);
}

TEST_F(AvoidSteepGrades, ZeroStrengthIsOff) {
  const auto off = route(steep_map, {"A", "C"});
  const auto zero = route(steep_map, {"A", "C"}, {{"/costing_options/auto/grade_avoidance", "0"}});
  EXPECT_EQ(names(zero), names(off));
  EXPECT_EQ(zero.directions().routes(0).legs(0).shape(),
            off.directions().routes(0).legs(0).shape());
}

// A climb and a descent are both avoided: the descent is the brake-fade risk for a heavy rig.
TEST_F(AvoidSteepGrades, AvoidsTheClimbAndTheDescent) {
  for (const auto& strength : kOnStrengths) {
    const std::unordered_map<std::string, std::string> on{{kGradeAvoidance, strength}};
    EXPECT_EQ(names(route(steep_map, {"A", "C"}, on)), kValley) << strength;
    EXPECT_EQ(names(route(steep_map, {"C", "A"}, on)), kValley) << strength;
  }
}

// Strength scales the surcharge: a token amount does not justify a 40% longer drive.
TEST_F(AvoidSteepGrades, WeakStrengthKeepsTheShortRoute) {
  EXPECT_EQ(names(route(steep_map, {"A", "C"}, {{"/costing_options/auto/grade_avoidance", "0.1"}})),
            kPass);
}

// Strength sets how long a detour is worth taking. On bin 10 the surcharge is 3 x strength
// times the pass's driving time, on top of its normal cost (0.85 x driving time on this
// rural road), so the pass costs as much as a flat road taking 1 + 3 x strength / 0.85 times
// as long: 4.5x at strength 1, 8.1x at 2. The slow valley takes about 5.9x as long, so
// strength 1 keeps the pass and strength 2 takes the valley.
TEST_F(AvoidSteepGrades, StrongerStrengthAcceptsLongerDetours) {
  const auto pass = route(slow_valley_map, {"A", "C"});
  // The valley's own time, from the route the strongest setting takes.
  const auto valley = route(slow_valley_map, {"A", "C"}, {{kGradeAvoidance, "4"}});
  ASSERT_EQ(names(pass), kPass);
  ASSERT_EQ(names(valley), kValley);
  const double ratio = valley.directions().routes(0).legs(0).summary().time() /
                       pass.directions().routes(0).legs(0).summary().time();
  // Between the pass's cost at strength 1 and at 2, with room on both sides.
  ASSERT_GT(ratio, 5.0);
  ASSERT_LT(ratio, 7.0);

  EXPECT_EQ(names(route(slow_valley_map, {"A", "C"}, {{kGradeAvoidance, "1"}})), kPass);
  EXPECT_EQ(names(route(slow_valley_map, {"A", "C"}, {{kGradeAvoidance, "2"}})), kValley);
  EXPECT_EQ(names(route(slow_valley_map, {"C", "A"}, {{kGradeAvoidance, "2"}})), kValley);
}

// Grades an ordinary car or rig climbs without thinking about it cost nothing.
TEST_F(AvoidSteepGrades, GentleGradesAreFree) {
  for (const auto& strength : {"1", "2", "4"}) {
    const std::unordered_map<std::string, std::string> on{{kGradeAvoidance, strength}};
    EXPECT_EQ(names(route(gentle_map, {"A", "C"}, on)), kPass) << strength;
    EXPECT_EQ(names(route(gentle_map, {"C", "A"}, on)), kPass) << strength;
  }
}

// The time the route reports is real driving time; the surcharge only steers.
TEST_F(AvoidSteepGrades, ReportedTimeIsUnpenalized) {
  const auto valley_only = route(steep_map, {"A", "D", "E", "C"});
  double valley_time = 0;
  for (const auto& leg : valley_only.directions().routes(0).legs())
    valley_time += leg.summary().time();
  for (const auto& strength : kOnStrengths) {
    const auto avoided = route(steep_map, {"A", "C"}, {{kGradeAvoidance, strength}});
    EXPECT_NEAR(avoided.directions().routes(0).legs(0).summary().time(), valley_time, 1.0)
        << strength;
  }
}

// Like every ranged costing option, a value outside [0,4] falls back to the default (off)
// with a warning rather than being clamped or rejected.
TEST_F(AvoidSteepGrades, OutOfRangeStrengthFallsBackToOff) {
  for (const auto* value : {"50", "-1"}) {
    const auto result = route(steep_map, {"A", "C"}, {{"/costing_options/auto/grade_avoidance", value}});
    EXPECT_EQ(names(result), kPass) << value;
    EXPECT_GT(result.info().warnings_size(), 0) << value;
  }
}

// The design decision that matters most. Pass Road is a premier byway (scenic cost x0.05)
// and very curvy (cost / 150), so Prefer Scenic and Prefer Curvy both take it by a wide
// margin. The grade surcharge is charged on the edge's cost *before* those discounts, so from
// strength 1 up the steep pass costs more than the flat valley road under either preference.
// Charged on the discounted cost it would be worth 5% (scenic) or under 1% (curvy) of that,
// and the route would stay on the pass.
TEST_F(AvoidSteepGrades, SteepGradesOutweighScenicAndCurvy) {
  for (const auto* pref : {"/costing_options/auto/prefer_scenic_roads",
                           "/costing_options/auto/prefer_curvy_roads"}) {
    EXPECT_EQ(names(route(steep_map, {"A", "C"}, {{pref, "1"}})), kPass) << pref;
    for (const auto& strength : kOnStrengths) {
      EXPECT_EQ(names(route(steep_map, {"A", "C"}, {{pref, "1"}, {kGradeAvoidance, strength}})),
                kValley)
          << pref << " " << strength;
      EXPECT_EQ(names(route(steep_map, {"C", "A"}, {{pref, "1"}, {kGradeAvoidance, strength}})),
                kValley)
          << pref << " " << strength;
    }
  }
}

// Under scenic costing the flat byway keeps its full discount, so grade avoidance does not
// push a route off a scenic road that isn't steep: the gentle pass stays the choice.
TEST_F(AvoidSteepGrades, FlatScenicRoadKeepsItsDiscount) {
  for (const auto& strength : kOnStrengths) {
    EXPECT_EQ(names(route(gentle_map, {"A", "C"},
                          {{"/costing_options/auto/prefer_scenic_roads", "1"},
                           {kGradeAvoidance, strength}})),
              kPass)
        << strength;
  }
}

// --- The shortcut flag -----------------------------------------------------------------------
//
// A shortcut's own grade is averaged over its whole shape, so a climb inside it -- or a climb
// and the descent after it -- can read flat. The tile build flags every shortcut that
// supersedes a steep edge, and the costing refuses flagged shortcuts while the option is on,
// so the search walks the superseded edges and each pays its own surcharge.

namespace {

// One road, three ways, so B and C are graph nodes the shortcut builder merges across: the
// shortcut runs A to D (and D to A) over AB, BC and CD.
const std::string kChain = R"(
    A---B---C---D
)";

const gurka::ways kChainWays = {
    {"AB", {{"highway", "primary"}, {"name", "Ridge Highway"}, {"maxspeed", "80"}}},
    {"BC", {{"highway", "primary"}, {"name", "Ridge Highway"}, {"maxspeed", "80"}}},
    {"CD", {{"highway", "primary"}, {"name", "Ridge Highway"}, {"maxspeed", "80"}}},
};

const gurka::ways kMotorwayChainWays = {
    {"AB", {{"highway", "motorway"}, {"name", "Ridge Freeway"}, {"maxspeed", "100"}}},
    {"BC", {{"highway", "motorway"}, {"name", "Ridge Freeway"}, {"maxspeed", "100"}}},
    {"CD", {{"highway", "motorway"}, {"name", "Ridge Freeway"}, {"maxspeed", "100"}}},
};

// Every edge flat except B-C, which gets `up` from B to C and `down` back; then the flags.
gurka::map build_chain(const std::string& dir,
                       uint32_t up,
                       uint32_t down,
                       const gurka::ways& ways = kChainWays) {
  const auto layout = gurka::detail::map_to_coordinates(kChain, kGridSize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, dir);
  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  const auto bc = std::get<0>(gurka::findEdgeByNodes(*reader, layout, "B", "C"));
  const auto cb = std::get<0>(gurka::findEdgeByNodes(*reader, layout, "C", "B"));
  test::customize_edges(map.config, [&](const baldr::GraphId& id, baldr::DirectedEdge& e) {
    e.set_weighted_grade(id == bc ? up : (id == cb ? down : 6));
  });
  mjolnir::ElevationBuilder::FlagSteepShortcuts(map.config);
  return map;
}

const baldr::DirectedEdge* shortcut(const gurka::map& map, const std::string& from,
                                    const std::string& to,
                                    std::shared_ptr<baldr::GraphReader>& reader) {
  reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  return std::get<1>(gurka::findEdgeByNodes(*reader, map.nodes, from, to));
}

sif::cost_ptr_t auto_cost(const gurka::map& map, const std::string& costing_options) {
  const auto& a = map.nodes.at("A");
  const auto& d = map.nodes.at("D");
  const std::string req = R"({"locations":[{"lat":)" + std::to_string(a.lat()) + R"(,"lon":)" +
                          std::to_string(a.lng()) + R"(},{"lat":)" + std::to_string(d.lat()) +
                          R"(,"lon":)" + std::to_string(d.lng()) +
                          R"(}],"costing":"auto","costing_options":{"auto":)" + costing_options +
                          "}}";
  Api request;
  ParseApi(req, Options::route, request);
  return sif::CostFactory().Create(request.options());
}

} // namespace

TEST(AvoidSteepGradesShortcuts, ShortcutOverASteepEdgeIsFlagged) {
  const auto map = build_chain("test/data/gurka_steep_shortcut", kSteepUp, kSteepDown);
  std::shared_ptr<baldr::GraphReader> reader;
  for (const auto& [from, to] : std::vector<std::pair<std::string, std::string>>{{"A", "D"},
                                                                                 {"D", "A"}}) {
    const auto* edge = shortcut(map, from, to, reader);
    ASSERT_NE(edge, nullptr) << from << to;
    ASSERT_TRUE(edge->is_shortcut()) << from << to;
    EXPECT_TRUE(edge->hides_steep_grade()) << from << to;
  }
}

TEST(AvoidSteepGradesShortcuts, ShortcutOverGentleEdgesIsNotFlagged) {
  const auto map = build_chain("test/data/gurka_gentle_shortcut", kGentleUp, kGentleDown);
  std::shared_ptr<baldr::GraphReader> reader;
  const auto* edge = shortcut(map, "A", "D", reader);
  ASSERT_NE(edge, nullptr);
  ASSERT_TRUE(edge->is_shortcut());
  EXPECT_FALSE(edge->hides_steep_grade());
}

// Flagging again after the grades change clears a flag that no longer applies, so a rerun
// on the same tiles never leaves a stale one.
TEST(AvoidSteepGradesShortcuts, FlagFollowsTheGrades) {
  const auto map = build_chain("test/data/gurka_reflag_shortcut", kSteepUp, kSteepDown);
  test::customize_edges(map.config,
                        [](const baldr::GraphId&, baldr::DirectedEdge& e) { e.set_weighted_grade(6); });
  mjolnir::ElevationBuilder::FlagSteepShortcuts(map.config);
  std::shared_ptr<baldr::GraphReader> reader;
  const auto* edge = shortcut(map, "A", "D", reader);
  ASSERT_NE(edge, nullptr);
  EXPECT_FALSE(edge->hides_steep_grade());
}

// The search asks the costing before it takes a shortcut. With the option on, a flagged
// shortcut is refused and an unflagged one taken; with it off, every shortcut is taken as
// before, which is what keeps routes without the option unchanged.
TEST(AvoidSteepGradesShortcuts, OnlyTheOptionRefusesFlaggedShortcuts) {
  const auto map = build_chain("test/data/gurka_costing_shortcut", kSteepUp, kSteepDown);
  std::shared_ptr<baldr::GraphReader> reader;
  const auto* flagged = shortcut(map, "A", "D", reader);
  ASSERT_NE(flagged, nullptr);
  ASSERT_TRUE(flagged->hides_steep_grade());
  baldr::DirectedEdge unflagged = *flagged;
  unflagged.set_hides_steep_grade(false);

  const auto on = auto_cost(map, R"({"grade_avoidance":1})");
  EXPECT_FALSE(on->AllowShortcut(flagged));
  EXPECT_TRUE(on->AllowShortcut(&unflagged));

  const auto off = auto_cost(map, "{}");
  EXPECT_TRUE(off->AllowShortcut(flagged));
  EXPECT_TRUE(off->AllowShortcut(&unflagged));
}

// The surcharge is a multiple of the edge's plain driving time, so a steep grade costs the
// same whatever else is set. Charged on the cost after the other preferences it compounded
// with them: Avoid Highways makes a motorway cost 9x, and a steep motorway's surcharge with
// it, which sent avoid-highways trips on detours of 8 hours and more.
TEST(AvoidSteepGradesCost, SurchargeIgnoresOtherPreferences) {
  const auto map =
      build_chain("test/data/gurka_steep_motorway", kSteepUp, kSteepDown, kMotorwayChainWays);
  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  const auto [flat_id, flat] =
      gurka::findEdgeByNodes(*reader, map.nodes, "A", "B");
  const auto [steep_id, steep] =
      gurka::findEdgeByNodes(*reader, map.nodes, "B", "C");
  ASSERT_EQ(steep->weighted_grade(), kSteepUp);
  ASSERT_EQ(flat->weighted_grade(), 6u);
  ASSERT_EQ(steep->length(), flat->length());

  auto surcharge = [&](const std::string& options, float& flat_secs) {
    const auto cost = auto_cost(map, options);
    uint8_t flow = 0;
    const auto f = cost->EdgeCost(flat, flat_id, reader->GetGraphTile(flat_id),
                                  baldr::TimeInfo::invalid(), flow);
    const auto s = cost->EdgeCost(steep, steep_id, reader->GetGraphTile(steep_id),
                                  baldr::TimeInfo::invalid(), flow);
    flat_secs = f.secs;
    return s.cost - f.cost;
  };
  float secs = 0;
  const float plain = surcharge(R"({"grade_avoidance":2})", secs);
  // Bin 10 charges 3 per unit of strength: 6x the edge's driving time at strength 2.
  EXPECT_NEAR(plain, 6.0f * secs, 0.01f * plain);
  for (const auto* other : {R"({"grade_avoidance":2,"use_highways":0})",
                            R"({"grade_avoidance":2,"use_highways":1})",
                            R"({"grade_avoidance":2,"urban_avoidance":4})",
                            R"({"grade_avoidance":2,"use_tolls":0})"}) {
    EXPECT_NEAR(surcharge(other, secs), plain, 0.01f * plain) << other;
  }
}

// --- Steep stretches in the route response ----------------------------------------------------
//
// With "steep_grades": true the route lists its steep climbs and descents for the app's warning
// pins: same-direction steep edges up to 500 m apart are one stretch, and a stretch counts once
// it holds 1 km of steep road.

namespace {

// 100 m per character: AB 1.1 km, BC 300 m, CD 1.1 km, DE 900 m, EF 700 m.
const std::string kStretchMap = R"(
    A----------B--C----------D--------E------F
)";

const gurka::ways kStretchWays = {
    {"AB", {{"highway", "primary"}, {"name", "Grade Road"}}},
    {"BC", {{"highway", "primary"}, {"name", "Grade Road"}}},
    {"CD", {{"highway", "primary"}, {"name", "Grade Road"}}},
    {"DE", {{"highway", "primary"}, {"name", "Grade Road"}}},
    {"EF", {{"highway", "primary"}, {"name", "Grade Road"}}},
};

// Each listed piece gets `bin` from its first node to its second and the mirror bin back;
// every other edge is flat.
gurka::map build_stretches(const std::string& dir,
                           const std::vector<std::tuple<std::string, std::string, uint32_t>>& bins) {
  const auto layout = gurka::detail::map_to_coordinates(kStretchMap, 100);
  auto map = gurka::buildtiles(layout, kStretchWays, {}, {}, dir);
  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  std::unordered_map<uint64_t, uint32_t> grade;
  for (const auto& [from, to, bin] : bins) {
    grade[std::get<0>(gurka::findEdgeByNodes(*reader, layout, from, to)).value] = bin;
    grade[std::get<0>(gurka::findEdgeByNodes(*reader, layout, to, from)).value] = 12 - bin;
  }
  test::customize_edges(map.config, [&](const baldr::GraphId& id, baldr::DirectedEdge& e) {
    auto it = grade.find(id.value);
    e.set_weighted_grade(it == grade.end() ? 6 : it->second);
  });
  return map;
}

rapidjson::Document route_json(const gurka::map& map,
                               const std::vector<std::string>& waypoints,
                               const std::unordered_map<std::string, std::string>& options) {
  std::string json;
  gurka::do_action(Options::route, map, waypoints, "auto", options, {}, &json);
  rapidjson::Document doc;
  doc.Parse(json.c_str());
  EXPECT_FALSE(doc.HasParseError());
  return doc;
}

void expect_at(const rapidjson::Value& point, const gurka::map& map, const std::string& node) {
  EXPECT_NEAR(point[0].GetDouble(), map.nodes.at(node).lng(), 1e-5) << node;
  EXPECT_NEAR(point[1].GetDouble(), map.nodes.at(node).lat(), 1e-5) << node;
}

const std::unordered_map<std::string, std::string> kWithStretches{{"/steep_grades", "1"}};

} // namespace

// Older callers see exactly the response they always did.
TEST(AvoidSteepGradesStretches, AbsentUnlessRequested) {
  const auto map = build_stretches("test/data/gurka_steep_stretches_absent", {{"A", "B", kSteepUp}});
  for (const auto& options : std::vector<std::unordered_map<std::string, std::string>>{
           {}, {{"/steep_grades", "0"}}}) {
    const auto doc = route_json(map, {"A", "F"}, options);
    ASSERT_TRUE(doc.HasMember("trip"));
    EXPECT_FALSE(doc["trip"].HasMember("steep_grades"));
  }
}

// AB and CD climb with a 300 m level bend between them: one 2.5 km climb from A to D. EF's
// 700 m climb, 900 m further on, is too short to report on its own.
TEST(AvoidSteepGradesStretches, NearbyPiecesJoinAndShortOnesDrop) {
  const auto map = build_stretches("test/data/gurka_steep_stretches",
                                   {{"A", "B", kSteepUp}, {"C", "D", kSteepUp}, {"E", "F", kSteepUp}});
  const auto doc = route_json(map, {"A", "F"}, kWithStretches);
  const auto& stretches = doc["trip"]["steep_grades"];
  ASSERT_EQ(stretches.Size(), 1u);
  const auto& s = stretches[0];
  EXPECT_STREQ(s["direction"].GetString(), "up");
  expect_at(s["begin"], map, "A");
  expect_at(s["end"], map, "D");
  EXPECT_NEAR(s["begin_m"].GetDouble(), 0.0, 1.0);
  EXPECT_NEAR(s["length_m"].GetDouble(), 2500.0, 20.0);
  EXPECT_NEAR(s["steep_m"].GetDouble(), 2200.0, 20.0);
}

// Driven the other way the same road is a descent, reported from where the driver meets it.
TEST(AvoidSteepGradesStretches, DirectionFollowsTravel) {
  const auto map = build_stretches("test/data/gurka_steep_stretches_reverse",
                                   {{"A", "B", kSteepUp}, {"C", "D", kSteepUp}, {"E", "F", kSteepUp}});
  const auto doc = route_json(map, {"F", "A"}, kWithStretches);
  const auto& stretches = doc["trip"]["steep_grades"];
  ASSERT_EQ(stretches.Size(), 1u);
  const auto& s = stretches[0];
  EXPECT_STREQ(s["direction"].GetString(), "down");
  expect_at(s["begin"], map, "D");
  expect_at(s["end"], map, "A");
  EXPECT_NEAR(s["begin_m"].GetDouble(), 1600.0, 20.0);
  EXPECT_NEAR(s["length_m"].GetDouble(), 2500.0, 20.0);
}

// A climb straight into a descent is two stretches, and a gap over 500 m splits a climb.
TEST(AvoidSteepGradesStretches, DirectionChangesAndLongGapsSplit) {
  const auto map = build_stretches(
      "test/data/gurka_steep_stretches_split",
      {{"A", "B", kSteepUp}, {"B", "C", kSteepUp}, {"C", "D", kSteepDown}, {"E", "F", kSteepUp}});
  auto doc = route_json(map, {"A", "D"}, kWithStretches);
  auto& stretches = doc["trip"]["steep_grades"];
  ASSERT_EQ(stretches.Size(), 2u);
  EXPECT_STREQ(stretches[0]["direction"].GetString(), "up");
  expect_at(stretches[0]["end"], map, "C");
  EXPECT_STREQ(stretches[1]["direction"].GetString(), "down");
  expect_at(stretches[1]["begin"], map, "C");

  // CD 1.1 km up, DE 900 m level, EF 700 m up: the gap closes CD's climb (reported) and EF's
  // stands alone (dropped, under 1 km).
  const auto split = build_stretches("test/data/gurka_steep_stretches_gap",
                                     {{"C", "D", kSteepUp}, {"E", "F", kSteepUp}});
  doc = route_json(split, {"A", "F"}, kWithStretches);
  auto& only = doc["trip"]["steep_grades"];
  ASSERT_EQ(only.Size(), 1u);
  expect_at(only[0]["begin"], split, "C");
  expect_at(only[0]["end"], split, "D");
}

// Gentle grades are not steep, and the list does not depend on the avoidance option.
TEST(AvoidSteepGradesStretches, GentleRoadsListNothing) {
  const auto map = build_stretches("test/data/gurka_steep_stretches_gentle",
                                   {{"A", "B", kGentleUp}, {"B", "C", kGentleUp}, {"C", "D", kGentleUp}});
  for (const auto& options : std::vector<std::unordered_map<std::string, std::string>>{
           kWithStretches, {{"/steep_grades", "1"}, {kGradeAvoidance, "2"}}}) {
    const auto doc = route_json(map, {"A", "F"}, options);
    ASSERT_TRUE(doc["trip"].HasMember("steep_grades"));
    EXPECT_EQ(doc["trip"]["steep_grades"].Size(), 0u);
  }
}

// Bridges and tunnels are never steep, however the ground under them climbs. The tile build's
// elevation stage reads a bridge or tunnel's grade from its two ends and clamps it to +/-3 %
// (weighted grade 4-8; src/mjolnir/elevationbuilder.cc). That clamp is upstream code this
// option leans on: without it the DEM would read a tunnel as the climb over the mountain above
// it, and Avoid Steep Grades would steer drivers off the Eisenhower Tunnel and onto the pass.
// So this runs the real elevation stage over a synthetic SRTM tile instead of setting grades.
namespace {

// N40W077 rising steadily east: 8450 m per degree of longitude, about 10 % at latitude 40.6
// (a degree of longitude is ~84.5 km there). Height depends on longitude only, so the
// tile's row order does not matter.
void write_east_rising_tile(const std::string& dir) {
  std::vector<int16_t> tile(3601 * 3601);
  for (size_t i = 0; i < 3601; ++i) {
    for (size_t j = 0; j < 3601; ++j) {
      const auto height = static_cast<int16_t>(std::lround(8450.0 * j / 3600.0));
      tile[i * 3601 + j] = static_cast<int16_t>(((height & 0xFF) << 8) | ((height >> 8) & 0xFF));
    }
  }
  std::ofstream file(dir + "/N40W077.hgt", std::ios::binary | std::ios::trunc);
  file.write(reinterpret_cast<const char*>(tile.data()), sizeof(int16_t) * tile.size());
  ASSERT_TRUE(file.good());
}

// Three parallel roads running east up the slope, about 1.7 km long and 200 m apart: an
// open road, a tunnel and a bridge. gurka's grid converts east-west metres at the equator's
// scale, so at this latitude 2.2 km of grid is ~1.7 km of road: over the 1 km a stretch needs
// before it is reported.
gurka::map build_on_slope(const std::string& dir) {
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  write_east_rising_tile(dir);

  const std::string ascii = R"(
    A----------B
    C----------D
    E----------F
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "primary"}, {"name", "Open Road"}}},
      {"CD", {{"highway", "primary"}, {"name", "Tunnel"}, {"tunnel", "yes"}, {"layer", "-1"}}},
      {"EF", {{"highway", "primary"}, {"name", "Bridge"}, {"bridge", "yes"}, {"layer", "1"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii, 200, {-76.6, 40.6});
  const auto pbf = dir + "/map.pbf";
  gurka::detail::build_pbf(layout, ways, {}, {}, pbf);

  gurka::map map;
  map.nodes = layout;
  map.config = test::make_config(dir, {});
  map.config.put("mjolnir.tile_dir", dir + "/tiles");
  map.config.put("additional_data.elevation", dir);
  mjolnir::build_tile_set(map.config, {pbf}, mjolnir::BuildStage::kInitialize,
                          mjolnir::BuildStage::kValidate);
  return map;
}

} // namespace

TEST(AvoidSteepGradesStructures, TunnelsAndBridgesAreNeverSteep) {
  const auto map = build_on_slope("test/data/gurka_steep_structures");
  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  auto grade = [&](const std::string& from, const std::string& to) {
    const auto* edge = std::get<1>(gurka::findEdgeByNodes(*reader, map.nodes, from, to));
    EXPECT_NE(edge, nullptr) << from << to;
    return edge ? edge->weighted_grade() : baldr::kFlatGradeBin;
  };

  // The open road reads the slope: steep up going east, steep down going west. Without this
  // the assertions below would pass on a map with no elevation at all.
  EXPECT_TRUE(baldr::is_steep_grade_bin(grade("A", "B")));
  EXPECT_GT(grade("A", "B"), baldr::kFlatGradeBin);
  EXPECT_TRUE(baldr::is_steep_grade_bin(grade("B", "A")));
  EXPECT_LT(grade("B", "A"), baldr::kFlatGradeBin);

  // The tunnel and the bridge climb the same slope, held to the clamp: still graded (so the
  // elevation reached them), never steep.
  for (const auto& [from, to] : std::vector<std::pair<std::string, std::string>>{
           {"C", "D"}, {"D", "C"}, {"E", "F"}, {"F", "E"}}) {
    const auto bin = grade(from, to);
    EXPECT_FALSE(baldr::is_steep_grade_bin(bin)) << from << to << " bin " << bin;
    EXPECT_NE(bin, baldr::kFlatGradeBin) << from << to << " read flat: no elevation?";
  }

  // And the warning pins agree: the open road is a reported climb, the tunnel and the bridge
  // list nothing.
  const auto open = route_json(map, {"A", "B"}, kWithStretches);
  ASSERT_EQ(open["trip"]["steep_grades"].Size(), 1u)
      << "open road " << open["trip"]["summary"]["length"].GetDouble() << " km";
  EXPECT_STREQ(open["trip"]["steep_grades"][0]["direction"].GetString(), "up");
  for (const auto& [from, to] : std::vector<std::pair<std::string, std::string>>{{"C", "D"},
                                                                                 {"E", "F"}}) {
    const auto doc = route_json(map, {from, to}, kWithStretches);
    EXPECT_EQ(doc["trip"]["steep_grades"].Size(), 0u) << from << to;
  }
}
