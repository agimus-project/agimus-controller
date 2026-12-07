// Port of agimus_controller/tests/test_mpc_data.py, plus copy_results and the
// real-time assignment of OcpDebugData.

#include <chrono>

#include "agimus_controller/mpc_data.hpp"
#include "rt_guard.hpp"

using agimus_controller::copy_results;
using agimus_controller::MpcDebugData;
using agimus_controller::OcpDebugData;
using agimus_controller::OcpResults;
using agimus_controller::Status;

constexpr std::size_t kN = 17;
constexpr Eigen::Index kNu = 12;
constexpr Eigen::Index kNx = 2 * kNu;

OcpResults make_random_results() {
  OcpResults r;
  r.resize(kN, kNx, kNx, kNu);
  for (auto& x : r.states) x.setRandom();
  for (auto& k : r.riccati_gains) k.setRandom();
  for (auto& u : r.feed_forward_terms) u.setRandom();
  for (auto& g : r.value_gradients) g.setRandom();
  for (auto& h : r.value_hessians) h.setRandom();
  return r;
}

TEST_CASE("OcpResults: resize sizes every entry (test_ocp_results)") {
  OcpResults r;
  r.resize(kN, kNx, kNx, kNu);
  REQUIRE(r.states.size() == kN + 1);
  REQUIRE(r.riccati_gains.size() == kN);
  REQUIRE(r.feed_forward_terms.size() == kN);
  CHECK(r.states[0].size() == kNx);
  CHECK(r.riccati_gains[0].rows() == kNu);
  CHECK(r.riccati_gains[0].cols() == kNx);
  CHECK(r.feed_forward_terms[0].size() == kNu);
  CHECK(r.states[kN].isZero());
  REQUIRE(r.value_gradients.size() == kN + 1);
  REQUIRE(r.value_hessians.size() == kN + 1);
  CHECK(r.value_gradients[kN].size() == kNx);
  CHECK(r.value_hessians[kN].rows() == kNx);
  CHECK(r.value_hessians[kN].cols() == kNx);

  // Resizing again to other sizes (setup) works.
  r.resize(3, 5, 4, 2);
  CHECK(r.states.size() == 4);
  CHECK(r.states[0].size() == 5);
  CHECK(r.riccati_gains[0].cols() == 4);
}

TEST_CASE("OcpDebugData and MpcDebugData: defaults and fields") {
  const OcpDebugData ocp;
  CHECK(ocp.result.states.empty());
  CHECK(ocp.references.empty());
  CHECK(ocp.residuals.empty());
  CHECK(ocp.kkt_norm == 0.0);
  CHECK(ocp.nb_iter == 0);
  CHECK(ocp.nb_qp_iter == 0);
  CHECK_FALSE(ocp.problem_solved);

  MpcDebugData mpc;
  CHECK(mpc.reference_id == -1);
  CHECK(mpc.duration_iteration == std::chrono::nanoseconds::zero());
  mpc.duration_iteration = std::chrono::nanoseconds(4);
  mpc.duration_horizon_update = std::chrono::nanoseconds(1);
  mpc.duration_generate_warm_start = std::chrono::nanoseconds(1);
  mpc.duration_ocp_solve = std::chrono::nanoseconds(2);
  CHECK(mpc.duration_iteration.count() == 4);
}

TEST_CASE("RtFree.copy_results: copies values of equal sizes") {
  const OcpResults src = make_random_results();
  OcpResults dst;
  dst.resize(kN, kNx, kNx, kNu);
  Status status = Status::kSizeMismatch;
  CHECK_RT_SAFE(status = copy_results(src, dst));
  CHECK(status == Status::kOk);
  CHECK(dst.states == src.states);
  CHECK(dst.riccati_gains == src.riccati_gains);
  CHECK(dst.feed_forward_terms == src.feed_forward_terms);
  CHECK(dst.value_gradients == src.value_gradients);
  CHECK(dst.value_hessians == src.value_hessians);
}

TEST_CASE("RtFree.copy_results: size mismatch leaves dst unchanged") {
  const OcpResults src = make_random_results();
  OcpResults dst;
  dst.resize(kN, kNx, kNx, kNu + 1);
  const OcpResults before = dst;
  Status status = Status::kOk;
  CHECK_RT_SAFE(status = copy_results(src, dst));
  CHECK(status == Status::kSizeMismatch);
  CHECK(dst.feed_forward_terms == before.feed_forward_terms);

  OcpResults shorter;
  shorter.resize(kN - 1, kNx, kNx, kNu);
  CHECK_RT_SAFE(status = copy_results(src, shorter));
  CHECK(status == Status::kSizeMismatch);
}

TEST_CASE("RtFree.OcpDebugData: assignment of equal sizes") {
  OcpDebugData src;
  src.result = make_random_results();
  src.references.push_back({"frame_pose", Eigen::MatrixXd::Random(7, 1)});
  src.residuals.push_back(
      {"joint_state_residual_of_the_goal", Eigen::MatrixXd::Random(kN, kNx)});
  src.kkt_norm = 1e-3;
  src.nb_iter = 4;
  src.nb_qp_iter = 37;
  src.problem_solved = true;
  OcpDebugData dst = src;  // setup: names and sizes
  dst.references[0].data.setZero();
  dst.residuals[0].data.setZero();
  dst.kkt_norm = 0.0;
  CHECK_RT_SAFE(dst = src);
  CHECK(dst.result.states == src.result.states);
  CHECK(dst.references[0].data == src.references[0].data);
  CHECK(dst.residuals[0].data == src.residuals[0].data);
  CHECK(dst.kkt_norm == src.kkt_norm);
  CHECK(dst.problem_solved);
}
