// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#ifndef CONTROLLER__LONGITUDINAL_MAP_HPP_
#define CONTROLLER__LONGITUDINAL_MAP_HPP_

#include <string>
#include <vector>

namespace controller
{

/**
 * @brief Throttle and brake commands for CARLA, both in [0, 1].
 */
struct PedalCommand
{
  double throttle{0.0};
  double brake{0.0};
};

/**
 * @brief Measured vehicle response: acceleration per throttle and per brake, by speed.
 *
 * Tables are in the format of Autoware's raw_vehicle_cmd_converter (accel_map.csv /
 * brake_map.csv): first row "default, v0, v1, ...", then one row per command value with
 * the acceleration it gave at each speed. validation/carla/longitudinal_map.py measures
 * them in CARLA. CARLA's throttle and brake are far from linear (a Prius brakes at
 * -2.1 m/s^2 with brake 0.2 and -8.3 with 0.5 at 8 m/s), so a linear accel-to-pedal
 * scaling asks for the wrong deceleration.
 */
class LongitudinalMap
{
public:
  /**
   * @brief Load both tables.
   * @throws std::runtime_error if a file is missing or malformed.
   */
  LongitudinalMap(const std::string & accel_map_path, const std::string & brake_map_path);

  /// Build from in-memory tables (rows: command values, columns: speeds).
  LongitudinalMap(
    std::vector<double> speeds, std::vector<double> throttles,
    std::vector<std::vector<double>> accel, std::vector<double> brakes,
    std::vector<std::vector<double>> brake_accel);

  /**
   * @brief Pedal command that gives the wanted acceleration at this speed.
   *
   * Uses the throttle if the wanted acceleration is at least what zero throttle gives
   * (coasting), otherwise the brake. Tables are made monotonic before inverting, so
   * measurement noise cannot make the inverse jump.
   */
  PedalCommand command(double acceleration, double speed) const;

  /// Acceleration with zero throttle and zero brake at this speed [m/s^2] (usually < 0).
  double coastAcceleration(double speed) const;

private:
  struct Table
  {
    std::vector<double> commands;              ///< increasing
    std::vector<std::vector<double>> values;   ///< [command][speed]
  };

  static Table readCsv(const std::string & path, std::vector<double> & speeds);
  double atSpeed(const Table & t, std::size_t row, double speed) const;
  void validateAndMakeMonotonic();

  std::vector<double> speeds_;
  Table accel_;
  Table brake_;
};

}  // namespace controller

#endif  // CONTROLLER__LONGITUDINAL_MAP_HPP_
