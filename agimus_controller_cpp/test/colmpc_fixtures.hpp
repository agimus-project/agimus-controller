#pragma once

// Fixtures of test_colmpc_activations.cpp, test_colmpc_residuals.cpp and
// test_colmpc_collision2.cpp: a one-model document, the collision panda's
// state (crocoddyl's or colmpc's) and geometry, the same model built by hand,
// and the calc/calcDiff comparison. Their own translation unit (compile RAM).

#include <colmpc/fwd.hpp>
#include <crocoddyl-toml/build.hpp>
#include <crocoddyl-toml/document.hpp>
#include <crocoddyl/core/fwd.hpp>
#include <crocoddyl/multibody/fwd.hpp>
#include <memory>
#include <string>

namespace colmpc_test {

inline constexpr double kDt = 0.01;
// The hand of the collision panda and the obstacle of its environment
// (agimus_controller::test::panda_with_obstacle()).
inline constexpr const char* kHand = "panda_hand_capsule_0";
inline constexpr const char* kObstacle = "obstacle1_capsule_0";

/// Registers agimus_controller_cpp's types and loads model "m" (`dynamics`,
/// euler, full actuation) followed by `model_tables` ([models.m.costs.*],
/// [models.m.constraints.*]).
crocoddyl_toml::Document load(const std::string& model_tables,
                              const std::string& dynamics = "free_fwd");

/// A new state over a copy of the collision panda's reduced model.
std::shared_ptr<crocoddyl::StateMultibody> panda_state();
/// A new copy of the collision panda's collision model.
std::shared_ptr<pinocchio::GeometryModel> panda_geometry();

/// colmpc's state over a copy of the collision panda's reduced model and
/// `geometry`, which it shares.
std::shared_ptr<colmpc::StateMultibody> colmpc_state(
    const std::shared_ptr<pinocchio::GeometryModel>& geometry);

/// Model "m" built by hand: Euler (kDt) over free forward dynamics with full
/// actuation.
std::shared_ptr<crocoddyl::ActionModelAbstract> hand_built(
    const std::shared_ptr<crocoddyl::StateMultibody>& state,
    const std::shared_ptr<crocoddyl::CostModelSum>& costs,
    const std::shared_ptr<crocoddyl::ConstraintModelManager>& constraints =
        nullptr);

/// The same over colmpc's free forward dynamics. colmpc's data needs a
/// constraint manager: `constraints` nullptr gives an empty one, as the
/// colmpc_free_fwd type does.
std::shared_ptr<crocoddyl::ActionModelAbstract> hand_built_colmpc(
    const std::shared_ptr<colmpc::StateMultibody>& state,
    const std::shared_ptr<crocoddyl::CostModelSum>& costs,
    std::shared_ptr<crocoddyl::ConstraintModelManager> constraints = nullptr);

/// CHECKs that calc and calcDiff of `a` and `b` agree to 1e-12 on random
/// states and controls.
void check_same(crocoddyl::ActionModelAbstract& a,
                crocoddyl::ActionModelAbstract& b,
                const crocoddyl::StateMultibody& state);

/// The costs of a node built from model "m".
const crocoddyl::CostModelSum& costs_of(
    const crocoddyl::ActionModelAbstract& node);

/// `{type = "colmpc_distance_collision", geometry_1 = g1, geometry_2 = g2}`
std::string collision_residual(const std::string& g1, const std::string& g2);

/// `{type = "colmpc_distance_collision2", geometry_1 = g1, geometry_2 = g2}`
std::string collision2_residual(const std::string& g1, const std::string& g2);

}  // namespace colmpc_test
