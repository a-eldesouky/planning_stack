// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "controller/longitudinal_map.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace controller
{

namespace
{

std::vector<std::string> splitCsv(const std::string & line)
{
  std::vector<std::string> out;
  std::stringstream ss(line);
  std::string cell;
  while (std::getline(ss, cell, ',')) {
    out.push_back(cell);
  }
  return out;
}

double parse(const std::string & s, const std::string & path)
{
  try {
    return std::stod(s);
  } catch (const std::exception &) {
    throw std::runtime_error("LongitudinalMap: bad number '" + s + "' in " + path);
  }
}

// Linear interpolation of y over increasing x, clamped at both ends.
double interp(const std::vector<double> & x, const std::vector<double> & y, double q)
{
  if (q <= x.front()) {
    return y.front();
  }
  if (q >= x.back()) {
    return y.back();
  }
  const auto it = std::upper_bound(x.begin(), x.end(), q);
  const std::size_t i = static_cast<std::size_t>(it - x.begin());
  const double t = (q - x[i - 1]) / (x[i] - x[i - 1]);
  return y[i - 1] + t * (y[i] - y[i - 1]);
}

}  // namespace

LongitudinalMap::LongitudinalMap(
  const std::string & accel_map_path, const std::string & brake_map_path)
{
  std::vector<double> brake_speeds;
  accel_ = readCsv(accel_map_path, speeds_);
  brake_ = readCsv(brake_map_path, brake_speeds);
  if (brake_speeds != speeds_) {
    throw std::runtime_error("LongitudinalMap: accel and brake maps use different speeds");
  }
  validateAndMakeMonotonic();
}

LongitudinalMap::LongitudinalMap(
  std::vector<double> speeds, std::vector<double> throttles,
  std::vector<std::vector<double>> accel, std::vector<double> brakes,
  std::vector<std::vector<double>> brake_accel)
: speeds_(std::move(speeds)),
  accel_{std::move(throttles), std::move(accel)},
  brake_{std::move(brakes), std::move(brake_accel)}
{
  validateAndMakeMonotonic();
}

LongitudinalMap::Table LongitudinalMap::readCsv(
  const std::string & path, std::vector<double> & speeds)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("LongitudinalMap: cannot open " + path);
  }
  std::string line;
  if (!std::getline(in, line)) {
    throw std::runtime_error("LongitudinalMap: empty file " + path);
  }
  const auto header = splitCsv(line);
  speeds.clear();
  for (std::size_t i = 1; i < header.size(); ++i) {
    speeds.push_back(parse(header[i], path));
  }
  Table t;
  while (std::getline(in, line)) {
    if (line.empty()) {
      continue;
    }
    const auto cells = splitCsv(line);
    if (cells.size() != speeds.size() + 1) {
      throw std::runtime_error("LongitudinalMap: wrong column count in " + path);
    }
    t.commands.push_back(parse(cells[0], path));
    std::vector<double> row;
    for (std::size_t i = 1; i < cells.size(); ++i) {
      row.push_back(parse(cells[i], path));
    }
    t.values.push_back(std::move(row));
  }
  return t;
}

void LongitudinalMap::validateAndMakeMonotonic()
{
  const auto check = [this](const Table & t, const char * name) {
      if (speeds_.size() < 2 || t.commands.size() < 2 || t.values.size() != t.commands.size()) {
        throw std::runtime_error(std::string("LongitudinalMap: too small ") + name);
      }
      for (std::size_t i = 1; i < t.commands.size(); ++i) {
        if (!(t.commands[i] > t.commands[i - 1])) {
          throw std::runtime_error(std::string("LongitudinalMap: commands not increasing in ") +
                                   name);
        }
      }
      for (const auto & row : t.values) {
        if (row.size() != speeds_.size()) {
          throw std::runtime_error(std::string("LongitudinalMap: ragged ") + name);
        }
      }
    };
  check(accel_, "accel map");
  check(brake_, "brake map");
  for (std::size_t i = 1; i < speeds_.size(); ++i) {
    if (!(speeds_[i] > speeds_[i - 1])) {
      throw std::runtime_error("LongitudinalMap: speeds not increasing");
    }
  }
  // More throttle never accelerates less, more brake never brakes less.
  for (std::size_t s = 0; s < speeds_.size(); ++s) {
    for (std::size_t r = 1; r < accel_.values.size(); ++r) {
      accel_.values[r][s] = std::max(accel_.values[r][s], accel_.values[r - 1][s]);
    }
    for (std::size_t r = 1; r < brake_.values.size(); ++r) {
      brake_.values[r][s] = std::min(brake_.values[r][s], brake_.values[r - 1][s]);
    }
  }
}

double LongitudinalMap::atSpeed(const Table & t, std::size_t row, double speed) const
{
  return interp(speeds_, t.values[row], speed);
}

double LongitudinalMap::coastAcceleration(double speed) const
{
  return atSpeed(accel_, 0, speed);
}

PedalCommand LongitudinalMap::command(double acceleration, double speed) const
{
  PedalCommand cmd;
  if (!std::isfinite(acceleration) || !std::isfinite(speed)) {
    cmd.brake = 1.0;
    return cmd;
  }
  const double coast = coastAcceleration(speed);
  if (acceleration >= coast) {
    std::vector<double> a(accel_.commands.size());
    for (std::size_t r = 0; r < a.size(); ++r) {
      a[r] = atSpeed(accel_, r, speed);
    }
    // a is non-decreasing; flat stretches would make the inverse ambiguous, so take the
    // first command reaching the wanted value.
    for (std::size_t r = 1; r < a.size(); ++r) {
      if (a[r] >= acceleration) {
        const double span = a[r] - a[r - 1];
        const double t = std::clamp(span > 1e-9 ? (acceleration - a[r - 1]) / span : 1.0, 0.0, 1.0);
        cmd.throttle = accel_.commands[r - 1] + t * (accel_.commands[r] - accel_.commands[r - 1]);
        return cmd;
      }
    }
    cmd.throttle = accel_.commands.back();
    return cmd;
  }
  std::vector<double> a(brake_.commands.size());
  for (std::size_t r = 0; r < a.size(); ++r) {
    a[r] = atSpeed(brake_, r, speed);
  }
  for (std::size_t r = 1; r < a.size(); ++r) {
    if (a[r] <= acceleration) {
      const double span = a[r - 1] - a[r];
      // Clamped: the brake table's zero row and the accel table's coast value come from
      // separate measurements, so the wanted value can sit just above a[0].
      const double t = std::clamp(span > 1e-9 ? (a[r - 1] - acceleration) / span : 1.0, 0.0, 1.0);
      cmd.brake = brake_.commands[r - 1] + t * (brake_.commands[r] - brake_.commands[r - 1]);
      return cmd;
    }
  }
  cmd.brake = brake_.commands.back();
  return cmd;
}

}  // namespace controller
