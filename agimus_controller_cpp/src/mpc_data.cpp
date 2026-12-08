#include "agimus_controller/mpc_data.hpp"

#include <algorithm>

namespace agimus_controller {

namespace {

template <typename T>
bool same_shapes(const std::vector<T>& a, const std::vector<T>& b) noexcept {
  if (a.size() != b.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].rows() != b[i].rows() || a[i].cols() != b[i].cols()) {
      return false;
    }
  }
  return true;
}

}  // namespace

void OcpResults::resize(std::size_t n_controls, Eigen::Index nx,
                        Eigen::Index ndx, Eigen::Index nu) {
  states.assign(n_controls + 1, Eigen::VectorXd::Zero(nx));
  riccati_gains.assign(n_controls, Eigen::MatrixXd::Zero(nu, ndx));
  feed_forward_terms.assign(n_controls, Eigen::VectorXd::Zero(nu));
}

Status copy_results(const OcpResults& src, OcpResults& dst) noexcept {
  if (!same_shapes(src.states, dst.states) ||
      !same_shapes(src.riccati_gains, dst.riccati_gains) ||
      !same_shapes(src.feed_forward_terms, dst.feed_forward_terms)) {
    return Status::kSizeMismatch;
  }
  // Same shapes: element-wise assignment, no allocation.
  std::copy(src.states.begin(), src.states.end(), dst.states.begin());
  std::copy(src.riccati_gains.begin(), src.riccati_gains.end(),
            dst.riccati_gains.begin());
  std::copy(src.feed_forward_terms.begin(), src.feed_forward_terms.end(),
            dst.feed_forward_terms.begin());
  return Status::kOk;
}

}  // namespace agimus_controller
