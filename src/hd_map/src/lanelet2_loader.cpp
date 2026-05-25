// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

// Load a Lanelet2 .osm map (Autoware layout, map frame metres in local_x / local_y / ele)
// into HDMap's planning structures.
//
// Connectivity comes from Lanelet2's own routing graph (German traffic rules, vehicles):
// successors and predecessors from following() / previous(), lane-change neighbours from
// left() / right(). Junction lanelets are those tagged turn_direction (map_builder writes it
// on every junction connector). Lanelet2 has no junction object, so junctions are formed
// here: two junction lanelets belong to the same junction when they leave the same lanelet
// or enter the same lanelet.

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_projection/LocalCartesian.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <vector>

#include "hd_map/hd_map.hpp"

namespace hd_map
{
namespace
{

std::string laneletName(lanelet::Id id) {return "lanelet_" + std::to_string(id);}

template<typename LineString>
std::vector<Point3D> toPoints(const LineString & ls)
{
  std::vector<Point3D> out;
  out.reserve(ls.size());
  for (const auto & p : ls) {
    out.push_back({p.x(), p.y(), p.z()});
  }
  return out;
}

std::vector<CenterlinePoint> toCenterline(const std::vector<Point3D> & pts)
{
  std::vector<CenterlinePoint> out;
  out.reserve(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    // heading along the line: forward difference, backward at the last point
    const size_t a = (i + 1 < pts.size()) ? i : (i > 0 ? i - 1 : i);
    const size_t b = (i + 1 < pts.size()) ? i + 1 : i;
    const double heading = std::atan2(pts[b].y - pts[a].y, pts[b].x - pts[a].x);
    out.push_back({pts[i], heading});
  }
  return out;
}

// Union-find over junction lanelet indices.
struct DisjointSet
{
  explicit DisjointSet(size_t n)
  : parent(n) {std::iota(parent.begin(), parent.end(), 0);}
  size_t find(size_t i)
  {
    while (parent[i] != i) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  }
  void join(size_t a, size_t b) {parent[find(a)] = find(b);}
  std::vector<size_t> parent;
};

}  // namespace

bool HDMap::loadLanelet2(const std::string & osm_path)
{
  if (!std::filesystem::exists(osm_path)) {
    return false;
  }
  lanelet::LaneletMapPtr map;
  try {
    lanelet::ErrorMessages errors;
    map = lanelet::load(
      osm_path, lanelet::projection::LocalCartesianProjector(lanelet::Origin({0.0, 0.0})),
      &errors);
  } catch (const std::exception &) {
    return false;
  }
  if (!map || map->laneletLayer.empty()) {
    return false;
  }

  const auto rules = lanelet::traffic_rules::TrafficRulesFactory::create(
    lanelet::Locations::Germany, lanelet::Participants::Vehicle);
  const auto graph = lanelet::routing::RoutingGraph::build(*map, *rules);

  lanelets_.clear();
  junctions_.clear();
  lanelet_index_.clear();
  junction_index_.clear();

  // lanelets, in id order so that runs are reproducible
  std::vector<lanelet::ConstLanelet> source(map->laneletLayer.begin(), map->laneletLayer.end());
  std::sort(source.begin(), source.end(), [](const auto & a, const auto & b) {
      return a.id() < b.id();
  });
  for (const auto & ll : source) {
    Lanelet lane;
    lane.id = laneletName(ll.id());
    lane.is_junction = ll.hasAttribute("turn_direction");
    lane.length_m = lanelet::geometry::length2d(ll);
    lane.centerline = toCenterline(toPoints(ll.centerline()));
    lane.left_boundary = toPoints(ll.leftBound());
    lane.right_boundary = toPoints(ll.rightBound());
    for (const auto & next : graph->following(ll, false)) {
      lane.successors.push_back(laneletName(next.id()));
    }
    for (const auto & prev : graph->previous(ll, false)) {
      lane.predecessors.push_back(laneletName(prev.id()));
    }
    if (const auto left = graph->left(ll)) {
      lane.left_neighbor = laneletName(left->id());
    }
    if (const auto right = graph->right(ll)) {
      lane.right_neighbor = laneletName(right->id());
    }
    lanelets_.push_back(std::move(lane));
  }
  buildLookupTables();

  // junctions: junction lanelets that leave or enter the same lanelet
  std::vector<size_t> inside;
  for (size_t i = 0; i < lanelets_.size(); ++i) {
    if (lanelets_[i].is_junction) {
      inside.push_back(i);
    }
  }
  DisjointSet sets(inside.size());
  std::map<std::string, size_t> first_from, first_into;
  for (size_t k = 0; k < inside.size(); ++k) {
    const Lanelet & lane = lanelets_[inside[k]];
    for (const auto & p : lane.predecessors) {
      const auto [it, added] = first_from.emplace(p, k);
      if (!added) {
        sets.join(k, it->second);
      }
    }
    for (const auto & s : lane.successors) {
      const auto [it, added] = first_into.emplace(s, k);
      if (!added) {
        sets.join(k, it->second);
      }
    }
  }
  std::map<size_t, int> junction_of_root;
  for (size_t k = 0; k < inside.size(); ++k) {
    const size_t root = sets.find(k);
    if (junction_of_root.find(root) == junction_of_root.end()) {
      const int id = static_cast<int>(junctions_.size());
      junction_of_root[root] = id;
      Junction j;
      j.id = id;
      junctions_.push_back(j);
    }
    Junction & j = junctions_[junction_of_root[root]];
    Lanelet & lane = lanelets_[inside[k]];
    lane.junction_id = j.id;
    j.internal_lane_ids.push_back(lane.id);
  }
  for (auto & j : junctions_) {
    double sx = 0.0, sy = 0.0;
    size_t n = 0;
    std::set<std::string> approaches;
    for (const auto & id : j.internal_lane_ids) {
      const Lanelet * lane = getLaneletById(id);
      for (const auto & p : lane->centerline) {
        sx += p.position.x;
        sy += p.position.y;
        ++n;
      }
      approaches.insert(lane->predecessors.begin(), lane->predecessors.end());
    }
    j.center_x = n ? sx / static_cast<double>(n) : 0.0;
    j.center_y = n ? sy / static_cast<double>(n) : 0.0;
    j.approach_lane_ids.assign(approaches.begin(), approaches.end());
    j.type = std::to_string(approaches.size()) + "_approach_lanes";
  }
  for (size_t i = 0; i < junctions_.size(); ++i) {
    junction_index_[junctions_[i].id] = i;
  }

  metadata_.map_name = std::filesystem::path(osm_path).stem().string();
  metadata_.format = "lanelet2_osm";
  metadata_.waypoint_spacing_m = 1.0;
  metadata_.total_lanelets = static_cast<int>(lanelets_.size());
  metadata_.total_junctions = static_cast<int>(junctions_.size());
  return true;
}

}  // namespace hd_map
