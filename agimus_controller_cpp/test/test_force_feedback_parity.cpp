// T8.4: parity of the force-feedback OCP files with Python's
// OCPCrocoForceFeedbackGeneric (ocp_force_feedback.toml, 3D and 1D soft
// contact), and the Rt tests of an Ocp with soft-contact nodes.

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <filesystem>
#include <string>
#include <vector>

#include "agimus_controller/ocp.hpp"
#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "mpc_fixtures.hpp"
#include "panda_ocp.hpp"
#include "rt_guard.hpp"

using agimus_controller::build_models_from_toml;
using agimus_controller::load_ocp_file;
using agimus_controller::Ocp;
using agimus_controller::OcpModels;
using agimus_controller::OcpParams;
using agimus_controller::Status;
using namespace agimus_controller::test;  // fixtures

constexpr double kTol = 1e-6;  // design.md, Python data: solver outputs

OcpModels models(const char* file, const OcpParams& params) {
  return build_models_from_toml(
      load_ocp_file(std::filesystem::path(AGIMUS_OCP_RESOURCES_DIR) / file),
      panda(), params);
}

double max_abs(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) {
  REQUIRE(a.rows() == b.rows());
  REQUIRE(a.cols() == b.cols());
  return (a - b).cwiseAbs().maxCoeff();
}

double max_abs(const std::vector<Eigen::VectorXd>& a,
               const std::vector<Eigen::VectorXd>& b) {
  REQUIRE(a.size() == b.size());
  double d = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
    d = std::max(d, max_abs(a[i], b[i]));
  return d;
}

std::vector<Eigen::VectorXd> repeat(const Eigen::VectorXd& v, std::size_t n) {
  return std::vector<Eigen::VectorXd>(n, v);
}

void check_parity(const char* file, const ForceFeedbackCase& g) {
  const OcpParams& params = force_feedback_data().params;
  Ocp ocp(models(file, params), params);
  const auto n = static_cast<std::size_t>(params.n_controls);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  const bool solved =
      ocp.solve(g.x0, repeat(g.warm_start_x, n + 1), repeat(g.warm_start_u, n));
  const auto& r = ocp.results();
  CHECK(solved == g.solution.problem_solved);
  CHECK(ocp.debug_data().nb_iter == g.solution.iterations);
  CHECK(ocp.debug_data().nb_qp_iter == g.solution.qp_iterations);
  const double d_xs = max_abs(r.states, g.solution.xs);
  const double d_us = max_abs(r.feed_forward_terms, g.solution.us);
  const double d_k0 = max_abs(r.riccati_gains.at(0), g.solution.K0);
  const double d_kkt = std::abs(ocp.debug_data().kkt_norm - g.solution.kkt);
  MESSAGE("ocp_force_feedback.toml "
          << std::string(file) << " max |C++ - Python|: xs " << d_xs << ", us "
          << d_us << ", K0 " << d_k0 << ", kkt " << d_kkt);
  CHECK(d_xs <= kTol);
  CHECK(d_us <= kTol);
  CHECK(d_k0 <= kTol);
  CHECK(d_kkt <= kTol);
}

TEST_CASE(
    "force_feedback_3d.toml equals OCPCrocoForceFeedbackGeneric, 3D "
    "soft contact") {
  check_parity("force_feedback_3d.toml", force_feedback_data().soft_contact_3d);
}

TEST_CASE(
    "force_feedback_1d.toml equals OCPCrocoForceFeedbackGeneric, 1D "
    "soft contact, contact off after half the horizon") {
  check_parity("force_feedback_1d.toml", force_feedback_data().soft_contact_1d);
}

// ---- RT ---------------------------------------------------------------------

// The 1D reference of ocp_force_feedback.toml switches the contact off halfway;
// shifting it by half the horizon switches every node that was on off and the
// reverse.
TEST_CASE("RtOcp.set_reference_weighted_trajectory: force-feedback OCP") {
  const ForceFeedbackCase& g = force_feedback_data().soft_contact_1d;
  const OcpParams& params = force_feedback_data().params;
  Ocp ocp(models("force_feedback_1d.toml", params), params);
  auto shifted = g.reference;
  std::rotate(shifted.begin(), shifted.begin() + shifted.size() / 2,
              shifted.end());
  const auto ptrs = pointers(g.reference);
  const auto shifted_ptrs = pointers(shifted);
  REQUIRE(ocp.set_reference_weighted_trajectory(ptrs) == Status::kOk);
  const auto n = static_cast<std::size_t>(params.n_controls);
  ocp.solve_without_limits(g.x0, repeat(g.x0, n + 1),
                           repeat(g.warm_start_u, n));

  Status status = Status::kOk;
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(shifted_ptrs));
  CHECK(status == Status::kOk);
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(ptrs));
  CHECK(status == Status::kOk);
}

// B7 with soft contact: rolling rotates the soft-contact updaters with their
// nodes. Points switch the contact every 7 ids and move the force; over
// ticks with a skip and a jump, every node equals the OCP without rolling.
TEST_CASE(
    "RtOcp.set_reference_weighted_trajectory: rolling force-feedback OCP") {
  const ForceFeedbackCase& g = force_feedback_data().soft_contact_1d;
  const OcpParams& params = force_feedback_data().params;
  const auto n = static_cast<std::size_t>(params.n_controls);
  OcpModels rolling_models = models("force_feedback_1d.toml", params);
  rolling_models.rolling_buffer = true;
  Ocp rolling(std::move(rolling_models), params);
  Ocp plain(models("force_feedback_1d.toml", params), params);
  std::vector<agimus_controller::WeightedTrajectoryPoint> points(
      n + 60, g.reference.front());
  for (std::size_t k = 0; k < points.size(); ++k) {
    points[k].id = static_cast<int>(k);
    points[k].ee_inputs[0].force.linear().z() = -10.0 - 0.1 * double(k);
    points[k].ee_inputs[0].w_force[2] = (k / 7) % 2 == 0 ? 1e-2 : 0.0;
  }
  std::vector<const agimus_controller::WeightedTrajectoryPoint*> horizon(n + 1);
  const auto at = [&](std::size_t start) {
    for (std::size_t i = 0; i <= n; ++i) horizon[i] = &points[start + i];
  };
  const auto xs = repeat(g.x0, n + 1);
  const auto us = repeat(g.warm_start_u, n);
  at(0);
  REQUIRE(rolling.set_reference_weighted_trajectory(horizon) == Status::kOk);
  rolling.solve_without_limits(g.x0, xs, us);  // warm-up
  at(1);  // node 0 is the old node 1: rotation
  Status status = Status::kSizeMismatch;
  CHECK_RT_SAFE(status = rolling.set_reference_weighted_trajectory(horizon));
  CHECK(status == Status::kOk);

  std::vector<std::size_t> starts;
  for (std::size_t t = 2; t <= 21; ++t) starts.push_back(t);
  for (std::size_t t = 23; t <= 30; ++t) starts.push_back(t);
  for (std::size_t t = 45; t <= 59; ++t) starts.push_back(t);
  for (const std::size_t start : starts) {
    CAPTURE(start);
    at(start);
    REQUIRE(rolling.set_reference_weighted_trajectory(horizon) == Status::kOk);
    REQUIRE(plain.set_reference_weighted_trajectory(horizon) == Status::kOk);
    rolling.problem()->calc(xs, us);
    plain.problem()->calc(xs, us);
    const auto& a = rolling.problem()->get_runningDatas();
    const auto& b = plain.problem()->get_runningDatas();
    for (std::size_t node = 0; node < a.size(); ++node) {
      CAPTURE(node);
      CHECK(a[node]->cost == doctest::Approx(b[node]->cost).epsilon(1e-14));
      // Contact off: force_feedback_mpc's calc leaves fout (the force
      // derivative) from the data's previous calc, so xnext depends on the
      // data's history (upstream bug, ledger.md T9.1). Compared when on.
      if (horizon[node]->ee_inputs[0].w_force[2] != 0.0) {
        CHECK(max_abs(a[node]->xnext, b[node]->xnext) == 0.0);
      }
    }
    CHECK(rolling.problem()->get_terminalData()->cost ==
          doctest::Approx(plain.problem()->get_terminalData()->cost));
  }
}

// R3: third-party allocation (rt_safety.md, Known violations): the crocoddyl
// and mim_solvers sites of test_ocp.cpp.
TEST_CASE("RtOcp.solve: force-feedback OCP" * doctest::may_fail()) {
  const ForceFeedbackCase& g = force_feedback_data().soft_contact_3d;
  const OcpParams& params = force_feedback_data().params;
  Ocp ocp(models("force_feedback_3d.toml", params), params);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  const auto n = static_cast<std::size_t>(params.n_controls);
  const auto xs = repeat(g.x0, n + 1);
  const auto us = repeat(g.warm_start_u, n);
  ocp.solve_without_limits(g.x0, xs, us);
  ocp.solve(g.x0, xs, us);
  CHECK_RT_SAFE_KNOWN_VIOLATION(
      for (int tick = 0; tick < 5; ++tick) { ocp.solve(g.x0, xs, us); });
}
