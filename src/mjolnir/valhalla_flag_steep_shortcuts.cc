#include "argparse_utils.h"
#include "mjolnir/elevationbuilder.h"
#include "mjolnir/util.h"

#include <boost/property_tree/ptree.hpp>
#include <cxxopts.hpp>

#include <cstdlib>
#include <filesystem>
#include <iostream>

using namespace valhalla::mjolnir;

namespace opt = cxxopts;

// Flags the shortcuts of a finished tile directory that supersede a steep edge
// (DirectedEdge::hides_steep_grade), for Avoid Steep Grades. valhalla_build_tiles does this at
// the end of its elevation stage; this tool exists for a tile set built before the flag, so it
// can be brought up to date without a rebuild: extract the tar to a directory, run this on it,
// and build the extract again. Needs the elevation stage to have run on the tiles; without
// grades nothing is steep and every flag is cleared.
int main(int argc, char** argv) {
  const auto program = std::filesystem::path(__FILE__).stem().string();
  boost::property_tree::ptree config;

  try {
    // clang-format off
    opt::Options options(
        program,
        std::string(program) + " " + VALHALLA_PRINT_VERSION + "\n\n"
        "Flags each shortcut in mjolnir.tile_dir that supersedes a steep edge, so Avoid Steep "
        "Grades can refuse it, and clears the flag on every other shortcut. Rewrites the "
        "tiles in place; never reads or writes a tile extract.\n");

    options.add_options()
      ("h,help", "Print usage")
      ("v,version", "Print the version of this software.")
      ("c,config", "Path to the configuration file.", opt::value<std::string>())
      ("i,inline-config", "Inline JSON config", opt::value<std::string>());
    // clang-format on

    const auto result = options.parse(argc, argv);
    if (!parse_common_args(program, options, result, &config, true))
      return EXIT_SUCCESS;
  } catch (cxxopts::exceptions::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  } catch (std::exception& e) {
    std::cerr << "Unable to parse command line options because: " << e.what() << "\n";
    return EXIT_FAILURE;
  }

  const auto tile_dir = config.get<std::string>("mjolnir.tile_dir", "");
  if (tile_dir.empty() || !std::filesystem::is_directory(tile_dir)) {
    std::cerr << "mjolnir.tile_dir is not a directory: '" << tile_dir << "'\n";
    return EXIT_FAILURE;
  }

  config.erase("statsd");
  ElevationBuilder::FlagSteepShortcuts(config);

  // The rewritten tiles carry new data hashes; refresh the tileset's build id from them.
  set_tileset_build_id(tile_dir);
  return EXIT_SUCCESS;
}
