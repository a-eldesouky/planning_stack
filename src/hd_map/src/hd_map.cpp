// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "hd_map/hd_map.hpp"

#include <limits>

namespace hd_map
{

bool HDMap::load(const std::string & path)
{
  // loaded once per instance
  if (loaded_) {
    return true;
  }
  loaded_ = loadLanelet2(path);
  return loaded_;
}

void HDMap::buildLookupTables()
{
  lanelet_index_.reserve(lanelets_.size());
  junction_index_.reserve(junctions_.size());

  for (size_t i = 0; i < lanelets_.size(); ++i) {
    lanelet_index_[lanelets_[i].id] = i;
  }

  for (size_t i = 0; i < junctions_.size(); ++i) {
    junction_index_[junctions_[i].id] = i;
  }
}

const std::vector<Lanelet> & HDMap::getAllLanelets() const {return lanelets_;}

const Lanelet * HDMap::getLaneletById(const std::string & id) const
{
  const auto it = lanelet_index_.find(id);
  if (it == lanelet_index_.end()) {
    return nullptr;
  }
  return &lanelets_[it->second];
}

const Lanelet * HDMap::getNearestLanelet(double x, double y) const
{
  const Lanelet * nearest = nullptr;
  double min_dist = std::numeric_limits<double>::max();

  for (const auto & lane : lanelets_) {
    for (const auto & pt : lane.centerline) {
      const double dx = pt.position.x - x;
      const double dy = pt.position.y - y;
      const double dist = dx * dx + dy * dy;

      if (dist < min_dist) {
        min_dist = dist;
        nearest = &lane;
      }
    }
  }
  return nearest;
}

std::vector<const Lanelet *> HDMap::getSuccessors(const std::string & id) const
{
  const Lanelet * lane = getLaneletById(id);
  if (!lane) {
    return {};
  }

  std::vector<const Lanelet *> result;
  result.reserve(lane->successors.size());
  for (const auto & succ_id : lane->successors) {
    const Lanelet * succ = getLaneletById(succ_id);
    if (succ) {
      result.push_back(succ);
    }
  }
  return result;
}

std::vector<const Lanelet *> HDMap::getPredecessors(const std::string & id) const
{
  const Lanelet * lane = getLaneletById(id);
  if (!lane) {
    return {};
  }

  std::vector<const Lanelet *> result;
  result.reserve(lane->predecessors.size());
  for (const auto & pred_id : lane->predecessors) {
    const Lanelet * pred = getLaneletById(pred_id);
    if (pred) {
      result.push_back(pred);
    }
  }
  return result;
}

const std::vector<Junction> & HDMap::getAllJunctions() const {return junctions_;}

const Junction * HDMap::getJunctionById(int junction_id) const
{
  const auto it = junction_index_.find(junction_id);
  if (it == junction_index_.end()) {
    return nullptr;
  }
  return &junctions_[it->second];
}

bool HDMap::isInJunction(const std::string & lanelet_id) const
{
  const Lanelet * lane = getLaneletById(lanelet_id);
  if (!lane) {
    return false;
  }
  return lane->is_junction;
}

}  // namespace hd_map
