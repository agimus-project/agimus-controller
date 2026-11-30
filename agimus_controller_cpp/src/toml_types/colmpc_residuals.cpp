// Build functions of the colmpc residuals of OCP files (doc/ocp_files.md,
// "Types registered by agimus_controller_cpp"). Their structs, parsing and
// registration are generated from schemas/toml/residual/ in namespace
// agimus_controller_cpp (crocoddyl_toml_add_types).
#include <colmpc/multibody.hpp>
#include <colmpc/residual-distance-collision-2.hpp>
#include <colmpc/residual-distance-collision.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <string>

#include "agimus_controller_cpp/residual/colmpc_distance_collision.hpp"
#include "agimus_controller_cpp/residual/colmpc_distance_collision2.hpp"

namespace agimus_controller_cpp {
namespace {

using crocoddyl_toml::Where;

pinocchio::GeomIndex geometry_id(const pinocchio::GeometryModel& geometry,
                                 const std::string& name, const Where& where,
                                 std::string_view key) {
  if (!geometry.existGeometryName(name)) {
    where.fail(key, "no object \"" + name + "\" in the collision model");
  }
  return geometry.getGeometryId(name);
}

/// The index of the pair (geometry_1, geometry_2) in `geometry`, added if
/// missing (PY/ocp/ocp_croco_generic.py:505-522, _collision_pair_id).
pinocchio::PairIndex collision_pair(pinocchio::GeometryModel& geometry,
                                    const std::string& name_1,
                                    const std::string& name_2,
                                    const Where& where) {
  const auto id_1 = geometry_id(geometry, name_1, where, "geometry_1");
  const auto id_2 = geometry_id(geometry, name_2, where, "geometry_2");
  if (id_1 == id_2) {
    where.fail("geometry_2", "the same object as geometry_1");
  }
  const pinocchio::CollisionPair pair(id_1, id_2);
  if (!geometry.existCollisionPair(pair)) geometry.addCollisionPair(pair);
  return geometry.findCollisionPair(pair);
}

}  // namespace

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const ColmpcDistanceCollisionResidualSpec& spec,
    const crocoddyl_toml::ResidualArgs& args, const Where& where) {
  const auto& geometry = args.context.geometry;
  if (geometry == nullptr) {
    where.fail("needs a collision model (BuildContext::geometry)");
  }
  const pinocchio::PairIndex pair =
      collision_pair(*geometry, spec.geometry_1, spec.geometry_2, where);
  return std::make_shared<colmpc::ResidualDistanceCollision>(
      args.context.state, args.nu, geometry, pair);
}

/// colmpc_distance_collision2 reads the distance that colmpc's free forward
/// dynamics computed in calc, so it needs colmpc's state, whose geometry model
/// holds its pair. The dynamics of its model is checked by
/// build_models_from_toml, from the document (ocp_files.md): crocoddyl-toml
/// does not give it to a residual.
std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const ColmpcDistanceCollision2ResidualSpec& spec,
    const crocoddyl_toml::ResidualArgs& args, const Where& where) {
  const auto state =
      std::dynamic_pointer_cast<colmpc::StateMultibody>(args.context.state);
  if (state == nullptr) {
    where.fail(
        "needs colmpc's StateMultibody (BuildContext::state) and "
        "dynamics = {type = \"colmpc_free_fwd\"}");
  }
  const auto& geometry = state->get_geometry();
  if (geometry == nullptr) {
    where.fail("colmpc's StateMultibody has no collision model");
  }
  if (args.context.geometry != nullptr && args.context.geometry != geometry) {
    where.fail(
        "BuildContext::geometry is not the collision model of colmpc's "
        "StateMultibody");
  }
  const pinocchio::PairIndex pair =
      collision_pair(*geometry, spec.geometry_1, spec.geometry_2, where);
  return std::make_shared<colmpc::ResidualDistanceCollision2>(state, args.nu,
                                                              pair);
}

}  // namespace agimus_controller_cpp
