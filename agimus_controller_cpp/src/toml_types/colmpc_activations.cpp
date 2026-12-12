// Build functions of the colmpc activations of OCP files (doc/ocp_files.md,
// "Types registered by agimus_controller_cpp"). Their structs, parsing and
// registration are generated from schemas/toml/activation/ in namespace
// agimus_controller_cpp (crocoddyl_toml_add_types).
#include <colmpc/quadratic-exp.hpp>

#include "agimus_controller_cpp/activation/colmpc_exp.hpp"
#include "agimus_controller_cpp/activation/colmpc_quad_exp.hpp"

namespace agimus_controller_cpp {

std::shared_ptr<crocoddyl::ActivationModelAbstract> build(
    const ColmpcExpActivationSpec& spec,
    const crocoddyl_toml::ActivationArgs& args, const crocoddyl_toml::Where&) {
  return std::make_shared<colmpc::ActivationModelExp>(args.nr, spec.alpha);
}

std::shared_ptr<crocoddyl::ActivationModelAbstract> build(
    const ColmpcQuadExpActivationSpec& spec,
    const crocoddyl_toml::ActivationArgs& args, const crocoddyl_toml::Where&) {
  return std::make_shared<colmpc::ActivationModelQuadExp>(args.nr, spec.alpha);
}

}  // namespace agimus_controller_cpp
