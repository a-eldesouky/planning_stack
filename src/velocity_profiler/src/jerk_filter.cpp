// Copyright 2026 Abdelrahman Eldesouky
// SPDX-License-Identifier: MIT

#include "velocity_profiler/jerk_filter.hpp"

#include <osqp.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <utility>

namespace velocity_profiler
{

namespace
{

constexpr double kInf = OSQP_INFTY;
constexpr double kMinSegment = 1e-3;  ///< [m] guards the jerk coefficient against ds -> 0

// Sparse matrix in compressed sparse column form, as OSQP takes it.
struct Csc
{
  std::vector<c_float> x;
  std::vector<c_int> i;
  std::vector<c_int> p;
};

Csc toCsc(const std::map<std::pair<c_int, c_int>, double> & entries, c_int cols)
{
  // Map keys are (col, row), so iteration is already column-major and row-sorted.
  Csc m;
  m.p.assign(static_cast<std::size_t>(cols) + 1, 0);
  for (const auto & [key, value] : entries) {
    m.x.push_back(value);
    m.i.push_back(key.second);
    ++m.p[static_cast<std::size_t>(key.first) + 1];
  }
  for (std::size_t c = 1; c < m.p.size(); ++c) {
    m.p[c] += m.p[c - 1];
  }
  return m;
}

class QpBuilder
{
public:
  explicit QpBuilder(c_int n)
  : n_(n), q_(static_cast<std::size_t>(n), 0.0) {}

  // Adds w * (sum_k c_k x_k - d)^2 to the objective (OSQP form 0.5 x'Px + q'x, P upper).
  void addSquare(const std::vector<std::pair<c_int, double>> & terms, double w, double d = 0.0)
  {
    // P_kl = 2 w c_k c_l; the double loop visits each off-diagonal pair twice, keep row <= col.
    for (const auto & [k, ck] : terms) {
      for (const auto & [l, cl] : terms) {
        if (k <= l) {
          P_[{l, k}] += 2.0 * w * ck * cl;
        }
      }
      q_[static_cast<std::size_t>(k)] += -2.0 * w * d * ck;
    }
  }

  void addLinear(c_int k, double c) {q_[static_cast<std::size_t>(k)] += c;}

  // Adds the row lo <= sum_k c_k x_k <= hi.
  void addRow(const std::vector<std::pair<c_int, double>> & terms, double lo, double hi)
  {
    for (const auto & [k, ck] : terms) {
      A_[{k, rows_}] += ck;
    }
    l_.push_back(lo);
    u_.push_back(hi);
    ++rows_;
  }

  c_int n() const {return n_;}
  c_int m() const {return rows_;}
  const std::map<std::pair<c_int, c_int>, double> & P() const {return P_;}
  const std::map<std::pair<c_int, c_int>, double> & A() const {return A_;}
  std::vector<c_float> & q() {return q_;}
  std::vector<c_float> & l() {return l_;}
  std::vector<c_float> & u() {return u_;}

private:
  c_int n_;
  c_int rows_{0};
  std::map<std::pair<c_int, c_int>, double> P_;  ///< key (col, row), row <= col
  std::map<std::pair<c_int, c_int>, double> A_;  ///< key (col, row)
  std::vector<c_float> q_;
  std::vector<c_float> l_;
  std::vector<c_float> u_;
};

struct WorkspaceDeleter
{
  void operator()(OSQPWorkspace * w) const {osqp_cleanup(w);}
};

}  // namespace

JerkFilterResult jerkFilter(
  const std::vector<double> & v_max, const std::vector<double> & segment_lengths,
  std::optional<double> initial_accel, double initial_accel_dt, const JerkFilterParams & params)
{
  JerkFilterResult result;
  const auto N = static_cast<c_int>(v_max.size());
  if (N < 2 || segment_lengths.size() + 1 != v_max.size()) {
    result.status = "bad input size";
    return result;
  }
  if (initial_accel && !(initial_accel_dt > 0.0)) {
    result.status = "initial_accel_dt must be > 0";
    return result;
  }

  // Variable layout: b (N) | a (N) | over-speed slack (N) | accel slack (N) |
  // jerk slack (N - 1) | initial jerk slack (1, only with initial_accel).
  const auto B = [](c_int i) {return i;};
  const auto A = [N](c_int i) {return N + i;};
  const auto D = [N](c_int i) {return 2 * N + i;};
  const auto S = [N](c_int i) {return 3 * N + i;};
  const auto E = [N](c_int i) {return 4 * N + i;};
  const c_int e_init = 5 * N - 1;
  const c_int n = 5 * N - 1 + (initial_accel ? 1 : 0);

  QpBuilder qp(n);

  // Jerk coefficient per segment: jerk ~= (a_{i+1} - a_i) * v / ds.
  std::vector<double> k(segment_lengths.size());
  for (std::size_t i = 0; i < segment_lengths.size(); ++i) {
    const double v_ref = 0.5 * (v_max[i] + v_max[i + 1]);
    k[i] = v_ref / std::max(segment_lengths[i], kMinSegment);
  }

  const double v0 = std::max(v_max[0], 0.0);

  for (c_int i = 0; i < N; ++i) {
    const double vm = std::max(v_max[static_cast<std::size_t>(i)], 0.0);

    if (i > 0) {
      qp.addLinear(B(i), -1.0);  // maximize speed
    }
    qp.addSquare({{D(i), 1.0}}, params.over_v_weight);
    qp.addSquare({{S(i), 1.0}}, params.over_a_weight);

    // b_0 is the start speed; elsewhere b >= 0.
    if (i == 0) {
      qp.addRow({{B(i), 1.0}}, v0 * v0, v0 * v0);
    } else {
      qp.addRow({{B(i), 1.0}}, 0.0, kInf);
    }
    // b_i <= v_max_i^2 + slack, and no slack at all where the bound is a stop.
    qp.addRow({{B(i), 1.0}, {D(i), -1.0}}, -kInf, vm * vm);
    qp.addRow({{D(i), 1.0}}, 0.0, vm < 1e-6 ? 0.0 : kInf);
    // -a_dec - slack <= a_i <= a_max + slack
    qp.addRow({{A(i), 1.0}, {S(i), -1.0}}, -kInf, params.a_max);
    qp.addRow({{A(i), 1.0}, {S(i), 1.0}}, -params.a_dec, kInf);
    qp.addRow({{S(i), 1.0}}, 0.0, kInf);
  }

  for (c_int i = 0; i + 1 < N; ++i) {
    const auto si = static_cast<std::size_t>(i);
    const double ds = std::max(segment_lengths[si], kMinSegment);

    // b_{i+1} - b_i = 2 a_i ds_i
    qp.addRow({{B(i + 1), 1.0}, {B(i), -1.0}, {A(i), -2.0 * ds}}, 0.0, 0.0);

    // jerk_min - slack <= k_i (a_{i+1} - a_i) <= jerk_max + slack
    qp.addRow({{A(i + 1), k[si]}, {A(i), -k[si]}, {E(i), -1.0}}, -kInf, params.jerk_max);
    qp.addRow({{A(i + 1), k[si]}, {A(i), -k[si]}, {E(i), 1.0}}, params.jerk_min, kInf);
    qp.addRow({{E(i), 1.0}}, 0.0, kInf);

    qp.addSquare({{A(i + 1), k[si]}, {A(i), -k[si]}}, params.jerk_weight);
    qp.addSquare({{E(i), 1.0}}, params.over_j_weight);
  }

  // Join this plan to the acceleration the previous plan had here, one replan period ago.
  if (initial_accel) {
    const double k0 = 1.0 / initial_accel_dt;
    const double a_prev = *initial_accel;
    qp.addRow({{A(0), k0}, {e_init, -1.0}}, -kInf, params.jerk_max + k0 * a_prev);
    qp.addRow({{A(0), k0}, {e_init, 1.0}}, params.jerk_min + k0 * a_prev, kInf);
    qp.addRow({{e_init, 1.0}}, 0.0, kInf);
    qp.addSquare({{A(0), k0}}, params.jerk_weight, k0 * a_prev);
    qp.addSquare({{e_init, 1.0}}, params.over_j_weight);
  }

  Csc P = toCsc(qp.P(), qp.n());
  Csc Am = toCsc(qp.A(), qp.n());

  OSQPData data{};
  data.n = qp.n();
  data.m = qp.m();
  csc P_csc{static_cast<c_int>(P.x.size()), qp.n(), qp.n(), P.p.data(), P.i.data(), P.x.data(), -1};
  csc A_csc{
    static_cast<c_int>(Am.x.size()), qp.m(), qp.n(), Am.p.data(), Am.i.data(), Am.x.data(), -1};
  data.P = &P_csc;
  data.A = &A_csc;
  data.q = qp.q().data();
  data.l = qp.l().data();
  data.u = qp.u().data();

  OSQPSettings settings{};
  osqp_set_default_settings(&settings);
  settings.verbose = 0;
  settings.polish = 1;
  settings.eps_abs = 1e-4;
  settings.eps_rel = 1e-4;
  settings.max_iter = params.max_iterations;

  OSQPWorkspace * raw_work = nullptr;
  if (osqp_setup(&raw_work, &data, &settings) != 0 || raw_work == nullptr) {
    result.status = "osqp_setup failed";
    return result;
  }
  std::unique_ptr<OSQPWorkspace, WorkspaceDeleter> work(raw_work);

  osqp_solve(work.get());
  const c_int status = work->info->status_val;
  result.status = work->info->status;
  if (status != OSQP_SOLVED && status != OSQP_SOLVED_INACCURATE) {
    return result;
  }

  const c_float * x = work->solution->x;
  result.velocity.resize(static_cast<std::size_t>(N));
  result.acceleration.resize(static_cast<std::size_t>(N));
  for (c_int i = 0; i < N; ++i) {
    const double b = x[B(i)];
    const double a = x[A(i)];
    if (!std::isfinite(b) || !std::isfinite(a)) {
      result.status = "non-finite solution";
      result.velocity.clear();
      result.acceleration.clear();
      return result;
    }
    result.velocity[static_cast<std::size_t>(i)] = std::sqrt(std::max(b, 0.0));
    result.acceleration[static_cast<std::size_t>(i)] = a;
  }
  result.success = true;
  return result;
}

}  // namespace velocity_profiler
