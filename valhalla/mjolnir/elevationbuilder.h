#ifndef VALHALLA_MJOLNIR_ELEVATIONBUILDER_H
#define VALHALLA_MJOLNIR_ELEVATIONBUILDER_H

#include <valhalla/baldr/graphid.h>

#include <boost/property_tree/ptree_fwd.hpp>

#include <deque>

namespace valhalla {
namespace mjolnir {

/**
 * Class used to add elevation data to the Valhalla graph tiles.
 */
class ElevationBuilder {
public:
  /**
   * @brief Add elevation information to the graph tiles.
   * param[in] config Config file to set ElevationBuilder properties
   * param[in] tile_ids Sequence of valhalla tile ids to build elevation tiles for.
   * @attention It is considered that tiles are from the directory specified in config file.
   */
  static void Build(const boost::property_tree::ptree& config,
                    std::deque<baldr::GraphId> tile_ids = {});

  /**
   * @brief Flag every shortcut that supersedes a steep edge (DirectedEdge::hides_steep_grade)
   * and clear the flag on every other shortcut. Needs grades on the regular edges, so it runs
   * at the end of Build; also runnable alone on a finished tile directory
   * (valhalla_flag_steep_shortcuts). Reads and rewrites the tile directory, never an extract.
   * param[in] config Config whose mjolnir.tile_dir holds the tiles.
   */
  static void FlagSteepShortcuts(const boost::property_tree::ptree& config);
};

} // namespace mjolnir
} // namespace valhalla

#endif // VALHALLA_MJOLNIR_ELEVATIONBUILDER_H
