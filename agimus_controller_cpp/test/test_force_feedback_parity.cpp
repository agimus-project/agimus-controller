// T8.4: parity of the force-feedback OCP files with Python's
// OCPCrocoForceFeedbackGeneric (ocp_force_feedback.toml, 3D and 1D soft
// contact), and the Rt tests of an Ocp with soft-contact nodes.

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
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
