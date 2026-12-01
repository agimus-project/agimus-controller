#pragma once

#include <crocoddyl-toml/document.hpp>
#include <filesystem>
#include <string>
#include <vector>

namespace agimus_controller {

/// One `visual_servoing` entry: the cost (a frame placement) whose reference
/// is world_T_object times the trajectory's object_T_frame.
struct VisualServoingSpec {
  std::string cost, world_frame, object_frame;
};

/// [agimus.running] or [agimus.terminal]. The order of every array is kept:
/// it is the order of the published references (ocp_files.md).
struct NodeDefinition {
  std::vector<std::string> update, update_frame_from_trajectory,
      collision_weight_from_trajectory;
  std::vector<std::string> publish_residuals;  ///< running only
  std::vector<VisualServoingSpec> visual_servoing;
};

/// The parsed [agimus] table.
struct OcpDefinition {
  std::string running_model, terminal_model;
  NodeDefinition running, terminal;
  bool rolling_buffer = false;  ///< Ocp, design.md B7
};

/// A loaded OCP file: crocoddyl-toml's document and its [agimus] table.
struct OcpFile {
  crocoddyl_toml::Document document;
  OcpDefinition definition;
};

/// Setup. Registers this library's crocoddyl-toml types (once), loads and
/// validates the file, then parses and checks [agimus] against the models
/// (doc/ocp_files.md). Throws crocoddyl_toml::ParseError, with
/// "file:line:col: key.path: message", for any error in the file.
OcpFile load_ocp_file(const std::filesystem::path& path);

}  // namespace agimus_controller
