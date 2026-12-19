#pragma once

#include <Eigen/Core>
#include <crocoddyl/core/fwd.hpp>
#include <crocoddyl/multibody/fwd.hpp>
#include <memory>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <vector>

#include "agimus_controller/mpc_data.hpp"
#include "agimus_controller/ocp_params.hpp"
#include "agimus_controller/robot_models.hpp"
#include "agimus_controller/status.hpp"
#include "agimus_controller/trajectory_point.hpp"

namespace agimus_controller {

struct OcpFile;  // ocp_definition.hpp (which pulls in toml++)

/// Initial guess of the OCP (Python WarmStartBase). `generate` is real-time:
/// it writes into `x0`, `xs` and `us`, which the caller sized at setup, and
/// never allocates. Each override carries its own @rt tag.
class WarmStart {
 public:
  virtual ~WarmStart() = default;
  virtual Status generate(
      const RobotState& x0_state,
      const std::vector<const WeightedTrajectoryPoint*>& horizon,
      Eigen::VectorXd& x0, std::vector<Eigen::VectorXd>& xs,
      std::vector<Eigen::VectorXd>& us) = 0;
  /// Real-time. Default: ignores the solution (only the shift warm start
  /// uses it).
  virtual void update_previous_solution(const OcpResults& previous);
};

/// Port of PY/warm_start_reference.py: the reference trajectory, with the
/// controls from inverse dynamics (RNEA).
class WarmStartReference : public WarmStart {
 public:
  /// Setup: copies the model and creates its data.
  explicit WarmStartReference(const pinocchio::Model& model);

  /// xs[0] = x0 = [x0_state.q, x0_state.v]; xs[i] = [q, qdot] of horizon[i];
  /// us[0] = rnea(x0_state.q, v, a); us[i] = rnea(horizon[i]) for
  /// 1 <= i < n - 1, with n = horizon.size(). `horizon[0]` and the
  /// acceleration of the last point are unused.
  /// Returns kSizeMismatch (and writes nothing) unless the state vectors have
  /// size nq/nv, the horizon holds n >= 1 non-null points of the right
  /// sizes, `x0` has size nq + nv, `xs` holds n states and `us` n - 1
  /// controls (sizes nq + nv and nv).
  /// @rt WarmStartReference::generate
  Status generate(const RobotState& x0_state,
                  const std::vector<const WeightedTrajectoryPoint*>& horizon,
                  Eigen::VectorXd& x0, std::vector<Eigen::VectorXd>& xs,
                  std::vector<Eigen::VectorXd>& us) override;

 private:
  pinocchio::Model model_;
  pinocchio::Data data_;
};

/// Port of PY/warm_start_shift_previous_solution.py: shifts the previous
/// solution by one dt. A step longer than dt is advanced by one dt with the
/// integrator, keeping its control.
///
/// A13 (B18, merged upstream): after the loop, the terminal state xs[N] is
/// always advanced by one dt step with us.back().
class WarmStartShiftPreviousSolution : public WarmStart {
 public:
  /// Setup: builds the integrator and sizes the copy of the previous
  /// solution, then calls the integrator once (warm-up). `params` must be
  /// finalized. Throws std::invalid_argument unless
  /// params.dt == params.timesteps[0] and every step is >= dt.
  WarmStartShiftPreviousSolution(const RobotModels& robot_models,
                                 const OcpParams& params);
  /// Setup, force feedback (T8.3, port of
  /// PY/warm_start_shift_previous_solution_force_feedback.py): the
  /// integrator is the running model of `file`, soft-contact
  /// (soft_contact_euler), without its costs and constraints, and x0 ends
  /// with x0_state.contact_force: its three components in 3D, its axis in
  /// 1D. Throws std::invalid_argument as the other constructor, or if the
  /// running model is not a soft-contact one. Only with
  /// AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK.
  WarmStartShiftPreviousSolution(const RobotModels& robot_models,
                                 const OcpParams& params, const OcpFile& file);
  ~WarmStartShiftPreviousSolution() override;

  /// Copies `previous` into the own storage. A solution of other sizes is
  /// ignored (the previous one, if any, is kept): the setup is wrong, and
  /// this function cannot report it.
  /// @rt WarmStartShiftPreviousSolution::update_previous_solution
  void update_previous_solution(const OcpResults& previous) override;

  /// Shifts the own copy of the previous solution in place, then copies it
  /// into `xs` and `us` and writes `x0 = [x0_state.q, x0_state.v]` (with
  /// force feedback, followed by the contact force). The horizon is
  /// ignored, as in Python.
  /// Returns kNoPreviousSolution before the first update_previous_solution,
  /// and kSizeMismatch (before shifting) unless the state vectors have size
  /// nq/nv, `x0` has size nx (nq + nv, plus nc with force feedback), `xs`
  /// holds n_controls + 1 states of size nx and `us` n_controls controls of
  /// size nv.
  /// @rt WarmStartShiftPreviousSolution::generate
  Status generate(const RobotState& x0_state,
                  const std::vector<const WeightedTrajectoryPoint*>& horizon,
                  Eigen::VectorXd& x0, std::vector<Eigen::VectorXd>& xs,
                  std::vector<Eigen::VectorXd>& us) override;

 private:
  /// Checks and copies the time steps.
  explicit WarmStartShiftPreviousSolution(const OcpParams& params);
  /// Sizes the copy of the previous solution and warms the integrator up.
  void set_integrator(
      std::shared_ptr<crocoddyl::ActionModelAbstract> integrator,
      std::size_t nq, std::size_t nv);
  void shift();

  std::vector<double> timesteps_;
  double dt_;
  Eigen::Index nq_ = 0;
  Eigen::Index nv_ = 0;
  /// Force feedback: the components of the contact force in the state.
  std::vector<Eigen::Index> force_axes_;
  std::shared_ptr<crocoddyl::ActionModelAbstract> integrator_;
  std::shared_ptr<crocoddyl::ActionDataAbstract> integrator_data_;
  OcpResults previous_;
  bool has_previous_ = false;
};

}  // namespace agimus_controller
