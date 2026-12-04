// Build function of the colmpc dynamics of OCP files (doc/ocp_files.md,
// "Types registered by agimus_controller_cpp"). Its struct, parsing and
// registration are generated from schemas/toml/dynamics/ in namespace
// agimus_controller_cpp (crocoddyl_toml_add_types).
#include <colmpc/free-fwddyn.hpp>
#include <colmpc/free-fwddyn.hxx>
#include <colmpc/multibody.hpp>
#include <crocoddyl/core/actuation-base.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>

#include "agimus_controller_cpp/dynamics/colmpc_free_fwd.hpp"

// crocoddyl's library has its free forward dynamics and StateMultibody for
// double: do not compile them again here (compile RAM, R6).
namespace crocoddyl {
extern template class StateMultibodyTpl<double>;
extern template class DifferentialActionModelFreeFwdDynamicsTpl<double>;
extern template struct DifferentialActionDataFreeFwdDynamicsTpl<double>;
}  // namespace crocoddyl

// colmpc's headers declare these instantiations `extern` and colmpc defines
// them only in its Python module (colmpc is header-only for C++): define
// them here, once for the library and its users. StateMultibody is in
// colmpc_state.cpp (compile RAM).
namespace colmpc {
template class DifferentialActionModelFreeFwdDynamicsTpl<double>;
template class DifferentialActionDataFreeFwdDynamicsTpl<double>;
}  // namespace colmpc

namespace agimus_controller_cpp {

std::shared_ptr<crocoddyl::DifferentialActionModelAbstract> build(
    const ColmpcFreeFwdDynamicsSpec&, const crocoddyl_toml::DynamicsArgs& args,
    const crocoddyl_toml::Where& where) {
  const auto state =
      std::dynamic_pointer_cast<colmpc::StateMultibody>(args.context.state);
  if (state == nullptr) {
    where.fail("needs colmpc's StateMultibody (BuildContext::state)");
  }
  if (state->get_geometry() == nullptr) {
    where.fail("colmpc's StateMultibody has no collision model");
  }
  if (args.context.geometry != nullptr &&
      args.context.geometry != state->get_geometry()) {
    where.fail(
        "BuildContext::geometry is not the collision model of colmpc's "
        "StateMultibody");
  }
  // colmpc's data reads the constraint manager's data without checking it:
  // a model without constraints gets an empty manager.
  auto constraints = args.constraints;
  if (constraints == nullptr) {
    constraints = std::make_shared<crocoddyl::ConstraintModelManager>(
        state, args.actuation->get_nu());
  }
  return std::make_shared<colmpc::DifferentialActionModelFreeFwdDynamics>(
      state, args.actuation, args.costs, constraints);
}

}  // namespace agimus_controller_cpp
