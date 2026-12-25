#include "baldr/graphconstants.h"
#include "gurka.h"

#include <gtest/gtest.h>

using namespace valhalla;

namespace {

using paths_t = std::vector<std::string>;

// The short way from A to D runs over BC, the road under test. It is in the middle because the
// engine doesn't apply restrictions to a route's first and last edge.
const std::string kMap = R"(
  A--B--C--D
  |        |
  E--------F
)";
const paths_t kShort = {"AB", "BC", "CD"};
const paths_t kLong = {"AEFD"};
const paths_t kShortBack = {"CD", "BC", "AB"};

gurka::map build(const std::string& dir,
                 const std::map<std::string, std::string>& bc_tags,
                 const gurka::nodes& nodes = {}) {
  std::map<std::string, std::string> bc = {{"highway", "primary"}};
  bc.insert(bc_tags.begin(), bc_tags.end());
  const gurka::ways ways = {{"AB", {{"highway", "primary"}}},
                            {"BC", bc},
                            {"CD", {{"highway", "primary"}}},
                            {"AEFD", {{"highway", "primary"}}}};
  return gurka::buildtiles(gurka::detail::map_to_coordinates(kMap, 100), ways, nodes, {},
                           "test/data/gurka_rig_bans_" + dir);
}

void expect_route(const gurka::map& map,
                  const std::unordered_map<std::string, std::string>& options,
                  const bool blocked,
                  const std::string& costing = "auto") {
  gurka::assert::raw::expect_path(gurka::do_action(Options::route, map, {"A", "D"}, costing, options),
                                  blocked ? kLong : kShort);
  gurka::assert::raw::expect_path(gurka::do_action(Options::route, map, {"D", "A"}, costing, options),
                                  blocked ? kLong : kShortBack);
}

const std::unordered_map<std::string, std::string> kMotorhome = {
    {"/costing_options/auto/motorhome", "1"}};
const std::unordered_map<std::string, std::string> kTrailer = {
    {"/costing_options/auto/trailer", "1"}};
const std::unordered_map<std::string, std::string> kBoth = {{"/costing_options/auto/motorhome", "1"},
                                                            {"/costing_options/auto/trailer", "1"}};

} // namespace

TEST(RigBans, MotorhomeBanBindsMotorhomesOnly) {
  const auto map = build("motorhome", {{"motorhome", "no"}});
  expect_route(map, {}, false);
  expect_route(map, {{"/costing_options/auto/motorhome", "0"}}, false);
  expect_route(map, kTrailer, false);
  expect_route(map, kMotorhome, true);
  expect_route(map, kBoth, true);
}

TEST(RigBans, TrailerBanBindsTowingOnly) {
  for (const std::string tag : {"trailer", "caravan"}) {
    const auto map = build(tag, {{tag, "no"}});
    expect_route(map, {}, false);
    expect_route(map, kMotorhome, false);
    expect_route(map, kTrailer, true);
    expect_route(map, kBoth, true);
  }
}

// Both bans and a size limit on one road: each binds on its own.
TEST(RigBans, SitsBesideASizeLimit) {
  const auto map =
      build("with_size",
            {{"motorhome", "no"}, {"trailer", "no"}, {"caravan", "no"}, {"maxlength", "7"}});
  expect_route(map, {}, false);
  expect_route(map, kMotorhome, true);
  expect_route(map, kTrailer, true);
  expect_route(map, {{"/costing_options/auto/length", "8"}}, true);
}

// Only "no" is a ban, and a tag on a node (campsites and parking carry these) is not about the road.
TEST(RigBans, OtherValuesAndNodesAreNotBans) {
  for (const std::string value : {"yes", "designated", "private", "permit"}) {
    const auto map = build("value", {{"motorhome", value}, {"trailer", value}, {"caravan", value}});
    expect_route(map, kBoth, false);
  }
  const auto map = build("node", {}, {{"B", {{"motorhome", "no"}, {"caravan", "no"}}}});
  expect_route(map, kBoth, false);
}

// The tag leaves the other costings alone.
TEST(RigBans, OtherCostingsIgnoreIt) {
  const auto map = build("costings", {{"motorhome", "no"}, {"trailer", "no"}});
  for (const std::string costing : {"truck", "bus", "taxi", "motorcycle"}) {
    expect_route(map, {}, false, costing);
  }
}

// A shortcut over a banned road carries the ban, so a long route can't slip through on it.
TEST(RigBans, ShortcutsCarryTheBan) {
  const std::string ascii_map = R"(
    A--B--C--D--E--F
    |              |
    G--------------H
  )";
  const std::map<std::string, std::string> motorway = {{"highway", "motorway"}, {"oneway", "no"}};
  auto banned = motorway;
  banned.insert({"trailer", "no"});
  const gurka::ways ways = {{"AB", motorway}, {"BC", motorway}, {"CD", banned},
                            {"DE", motorway}, {"EF", motorway}, {"AGHF", {{"highway", "primary"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 500);
  const auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_rig_bans_shortcut");

  baldr::GraphReader reader(map.config.get_child("mjolnir"));
  const auto AF = gurka::findEdgeByNodes(reader, layout, "A", "F");
  ASSERT_TRUE(std::get<1>(AF)->is_shortcut());
  bool found = false;
  for (const auto& r : reader.GetGraphTile(std::get<0>(AF))
                           ->GetAccessRestrictions(std::get<0>(AF).id(), baldr::kAutoAccess)) {
    found |= r.type() == baldr::AccessType::kNoTrailer;
  }
  EXPECT_TRUE(found);

  const auto route = [&](const auto& options) {
    return gurka::do_action(Options::route, map, {"A", "F"}, "auto", options);
  };
  gurka::assert::raw::expect_path(route(std::unordered_map<std::string, std::string>{}),
                                  {"AB", "BC", "CD", "DE", "EF"});
  gurka::assert::raw::expect_path(route(kMotorhome), {"AB", "BC", "CD", "DE", "EF"});
  gurka::assert::raw::expect_path(route(kTrailer), {"AGHF"});
}
