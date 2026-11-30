// T7.1: load_ocp_file and the [agimus] table (doc/ocp_files.md).

#include <doctest/doctest.h>
#include <unistd.h>

#include <crocoddyl-toml/errors.hpp>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "agimus_controller/ocp_definition.hpp"
#include "check_throws.hpp"

using agimus_controller::load_ocp_file;
using agimus_controller::OcpFile;
using crocoddyl_toml::ParseError;
using Names = std::vector<std::string>;

std::filesystem::path resource(const char* name) {
  return std::filesystem::path(AGIMUS_OCP_RESOURCES_DIR) / name;
}

// The models of the tests below: a running model with a state cost, a
// control cost, a frame placement and a frame translation (all
// weighted_quad), a quad-activation cost, and a constraint; a terminal model.
const char* const kModels = R"(
format = 1

[models.running]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.running.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.control_reg]
residual = {type = "control"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.goal]
residual = {type = "frame_placement", frame = "universe"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.tip]
residual = {type = "frame_translation", frame = "panda_hand"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.plain]
residual = {type = "state"}

[models.terminal]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.terminal.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

[models.terminal.costs.goal]
residual = {type = "frame_placement", frame = "universe"}
activation = {type = "weighted_quad", weights = 1.0}
)";

const char* const kHead = R"(
[agimus]
running_model = "running"
terminal_model = "terminal"
)";

// Writes `text` to a temporary file (named by pid: ctest runs cases in
// parallel) and loads it with load_ocp_file; the file is removed on return.
OcpFile load_text(const std::string& text) {
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("agimus_t71_" + std::to_string(getpid()) + "_" +
                     std::to_string(counter++) + ".toml");
  {
    std::ofstream out(path);
    out << text;
  }
  struct Remove {
    std::filesystem::path p;
    ~Remove() { std::filesystem::remove(p); }
  } remove{path};
  return load_ocp_file(path);
}

OcpFile with_agimus(const std::string& agimus) {
  return load_text(std::string(kModels) + kHead + agimus);
}

TEST_CASE("OcpDefinition goal_reaching.toml") {
  const OcpFile file = load_ocp_file(resource("goal_reaching.toml"));
  const auto& d = file.definition;
  CHECK(d.running_model == "running");
  CHECK(d.terminal_model == "terminal");
  CHECK(d.running.update == Names{"control_reg", "state_reg"});
  CHECK(d.running.update_frame_from_trajectory == Names{"goal_tracking"});
  CHECK(d.running.collision_weight_from_trajectory.empty());
  CHECK(d.running.publish_residuals.empty());
  CHECK(d.running.visual_servoing.empty());
  CHECK(d.terminal.update == Names{"state_reg"});
  CHECK(d.terminal.update_frame_from_trajectory == Names{"goal_tracking"});
  CHECK(d.terminal.collision_weight_from_trajectory.empty());
  CHECK(d.terminal.publish_residuals.empty());
  CHECK(d.terminal.visual_servoing.empty());
  CHECK_FALSE(d.rolling_buffer);
  CHECK(file.document.models.size() == 2);
  CHECK(file.document.models.count("running") == 1);
}

TEST_CASE("OcpDefinition panda_pick_and_place.toml") {
  const OcpFile file = load_ocp_file(resource("panda_pick_and_place.toml"));
  const auto& d = file.definition;
  CHECK(d.running_model == "running");
  CHECK(d.terminal_model == "terminal");
  CHECK(d.running.update == Names{"control_reg", "state_reg"});
  CHECK(d.running.update_frame_from_trajectory.empty());
  CHECK(d.running.collision_weight_from_trajectory.empty());
  CHECK(d.running.publish_residuals.empty());
  CHECK(d.running.visual_servoing.empty());
  CHECK(d.terminal.update == Names{"state_reg"});
  CHECK(d.terminal.update_frame_from_trajectory.empty());
  CHECK(d.terminal.visual_servoing.empty());
  CHECK_FALSE(d.rolling_buffer);
}

TEST_CASE("OcpDefinition visual_servoing.toml") {
  const OcpFile file = load_ocp_file(resource("visual_servoing.toml"));
  const auto& d = file.definition;
  CHECK(d.running.update == Names{"control_reg", "state_reg"});
  CHECK(d.terminal.update == Names{"state_reg"});
  for (const auto* node : {&d.running, &d.terminal}) {
    CHECK(node->update_frame_from_trajectory.empty());
    CHECK(node->collision_weight_from_trajectory.empty());
  }
  // As demo 04: visual servoing in the running model only.
  REQUIRE(d.running.visual_servoing.size() == 1);
  CHECK(d.running.visual_servoing[0].cost == "visual_servoing");
  CHECK(d.running.visual_servoing[0].world_frame == "universe");
  CHECK(d.running.visual_servoing[0].object_frame == "object");
  CHECK(d.terminal.visual_servoing.empty());
  CHECK(d.running.publish_residuals.empty());
  CHECK_FALSE(d.rolling_buffer);
}

// Demo 08: colmpc_free_fwd dynamics and a colmpc_distance_collision2
// constraint in both models; the frame costs follow their own frame.
#ifdef AGIMUS_CONTROLLER_WITH_COLMPC
TEST_CASE("OcpDefinition collision_avoidance.toml") {
  const OcpFile file = load_ocp_file(resource("collision_avoidance.toml"));
  const auto& d = file.definition;
  CHECK(d.running_model == "running");
  CHECK(d.terminal_model == "terminal");
  CHECK(d.running.update == Names{"control_reg", "state_reg",
                                  "target_pose_tracking",
                                  "target_rotation_tracking"});
  CHECK(d.terminal.update ==
        Names{"state_reg", "target_pose_tracking", "target_rotation_tracking"});
  for (const auto* node : {&d.running, &d.terminal}) {
    CHECK(node->update_frame_from_trajectory.empty());
    CHECK(node->collision_weight_from_trajectory.empty());
    CHECK(node->publish_residuals.empty());
    CHECK(node->visual_servoing.empty());
  }
  CHECK_FALSE(d.rolling_buffer);
  for (const char* name : {"running", "terminal"}) {
    CAPTURE(name);
    const auto& model = file.document.models.at(name);
    CHECK(model.dynamics.type == "colmpc_free_fwd");
    REQUIRE(model.constraints.count("collision") == 1);
    CHECK(model.constraints.at("collision").constraint.type == "residual");
  }
}
#else
TEST_CASE("OcpDefinition collision_avoidance.toml: colmpc types not built") {
  CHECK_THROWS_CONTAINING(load_ocp_file(resource("collision_avoidance.toml")),
                          ParseError, "colmpc_free_fwd");
}
#endif

TEST_CASE("OcpDefinition missing file") {
  CHECK_THROWS_AS(load_ocp_file(resource("does_not_exist.toml")), ParseError);
}

TEST_CASE("OcpDefinition every key, order and rolling_buffer") {
  const OcpFile file = with_agimus(R"(
rolling_buffer = true

[agimus.running]
update = ["state_reg", "control_reg", "tip"]
update_frame_from_trajectory = ["goal"]
publish_residuals = ["tip", "state_reg"]

[agimus.terminal]
update = ["goal", "state_reg"]
)");
  const auto& d = file.definition;
  CHECK(d.rolling_buffer);
  CHECK(d.running.update == Names{"state_reg", "control_reg", "tip"});
  CHECK(d.running.update_frame_from_trajectory == Names{"goal"});
  CHECK(d.running.publish_residuals == Names{"tip", "state_reg"});
  CHECK(d.terminal.update == Names{"goal", "state_reg"});
}

TEST_CASE("OcpDefinition node tables are optional") {
  const OcpFile file = with_agimus("");
  CHECK(file.definition.running.update.empty());
  CHECK(file.definition.terminal.update.empty());
}

TEST_CASE("OcpDefinition a cost in update and in update_frame is allowed") {
  const OcpFile file = with_agimus(R"(
[agimus.running]
update = ["goal"]
update_frame_from_trajectory = ["goal"]
)");
  CHECK(file.definition.running.update == Names{"goal"});
}

TEST_CASE("OcpDefinition errors name the file, the position and the key path") {
  // line 1 is empty (raw string starts with a newline): count from kModels.
  try {
    with_agimus("running_modl = \"x\"\n");
    FAIL("no exception");
  } catch (const ParseError& e) {
    const std::string what = e.what();
    CHECK(what.find("agimus_t71_") != std::string::npos);
    CHECK(what.find(".toml:") != std::string::npos);
    CHECK(what.find("agimus.running_modl") != std::string::npos);
  }
}

TEST_CASE("OcpDefinition [agimus] is required") {
  CHECK_THROWS_CONTAINING(load_text(kModels), ParseError, "[agimus]");
}

TEST_CASE("OcpDefinition unknown key") {
  CHECK_THROWS_CONTAINING(with_agimus("foo = 1\n"), ParseError,
                          "agimus.foo: unknown key");
  CHECK_THROWS_CONTAINING(with_agimus("[agimus.running]\nupdte = []\n"),
                          ParseError, "agimus.running.updte: unknown key");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.terminal]\nvisual_servoing = [{cost = \"goal\", "
                  "world_frame = \"a\", object_frame = \"b\", x = 1}]\n"),
      ParseError, "agimus.terminal.visual_servoing[0].x: unknown key");
}

TEST_CASE("OcpDefinition wrong type") {
  CHECK_THROWS_CONTAINING(with_agimus("rolling_buffer = 1\n"), ParseError,
                          "agimus.rolling_buffer: expected a boolean");
  CHECK_THROWS_CONTAINING(with_agimus("[agimus.running]\nupdate = \"goal\"\n"),
                          ParseError,
                          "agimus.running.update: expected an array");
  CHECK_THROWS_CONTAINING(with_agimus("[agimus.running]\nupdate = [1]\n"),
                          ParseError,
                          "agimus.running.update[0]: expected a string");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nvisual_servoing = [1]\n"), ParseError,
      "agimus.running.visual_servoing[0]: expected a table");
  CHECK_THROWS_CONTAINING(load_text("agimus = 3\n" + std::string(kModels)),
                          ParseError,
                          "agimus: ");  // rejected by crocoddyl-toml itself
}

TEST_CASE("OcpDefinition running_model and terminal_model") {
  const std::string text = std::string(kModels);
  CHECK_THROWS_CONTAINING(
      load_text(text + "[agimus]\nterminal_model = \"terminal\"\n"), ParseError,
      "agimus: missing key \"running_model\"");
  CHECK_THROWS_CONTAINING(
      load_text(text + "[agimus]\nrunning_model = \"running\"\n"), ParseError,
      "agimus: missing key \"terminal_model\"");
  CHECK_THROWS_CONTAINING(
      load_text(text + "[agimus]\nrunning_model = \"nope\"\n"
                       "terminal_model = \"terminal\"\n"),
      ParseError, "agimus.running_model: model \"nope\" is not in [models]");
  CHECK_THROWS_CONTAINING(
      load_text(text + "[agimus]\nrunning_model = \"running\"\n"
                       "terminal_model = \"nope\"\n"),
      ParseError, "agimus.terminal_model: model \"nope\" is not in [models]");
  CHECK_THROWS_CONTAINING(load_text(text + "[agimus]\nrunning_model = 1\n"
                                           "terminal_model = \"terminal\"\n"),
                          ParseError,
                          "agimus.running_model: expected a string");
}

TEST_CASE("OcpDefinition unknown cost name") {
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nupdate = [\"state_reg\", \"nope\"]\n"),
      ParseError,
      "agimus.running.update[1]: cost \"nope\" is not in models.running.costs");
  // goal exists in running but the terminal list is checked against terminal.
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.terminal]\nupdate = [\"control_reg\"]\n"),
      ParseError,
      "agimus.terminal.update[0]: cost \"control_reg\" is not in "
      "models.terminal.costs");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nupdate_frame_from_trajectory = [\"x\"]\n"),
      ParseError, "agimus.running.update_frame_from_trajectory[0]");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\npublish_residuals = [\"x\"]\n"),
      ParseError, "agimus.running.publish_residuals[0]");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nvisual_servoing = [{cost = \"x\", "
                  "world_frame = \"a\", object_frame = \"b\"}]\n"),
      ParseError, "agimus.running.visual_servoing[0].cost: cost \"x\"");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\ncollision_weight_from_trajectory = "
                  "[\"x\"]\n"),
      ParseError, "agimus.running.collision_weight_from_trajectory[0]");
}

TEST_CASE("OcpDefinition a cost under a list that its rule forbids") {
  // update: the residual type needs an update rule: a quad-activation cost
  // is not updatable.
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nupdate = [\"plain\"]\n"), ParseError,
      "activation \"quad\", an updated cost needs \"weighted_quad\"");
  // update_frame_from_trajectory: a frame residual only.
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nupdate_frame_from_trajectory = "
                  "[\"state_reg\"]\n"),
      ParseError,
      "agimus.running.update_frame_from_trajectory[0]: cost \"state_reg\" has "
      "residual type \"state\", which has no frame to follow");
  // visual_servoing: a frame placement only.
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nvisual_servoing = [{cost = \"tip\", "
                  "world_frame = \"a\", object_frame = \"b\"}]\n"),
      ParseError, "visual servoing needs \"frame_placement\"");
  // collision_weight_from_trajectory: a collision residual only.
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\ncollision_weight_from_trajectory = "
                  "[\"goal\"]\n"),
      ParseError, "which is not a collision residual");
}

TEST_CASE("OcpDefinition visual_servoing and update_frame_from_trajectory") {
  const std::string vs =
      "visual_servoing = [{cost = \"goal\", world_frame = \"universe\", "
      "object_frame = \"obj\"}]\n";
  const OcpFile file = with_agimus("[agimus.running]\n" + vs);
  REQUIRE(file.definition.running.visual_servoing.size() == 1);
  CHECK(file.definition.running.visual_servoing[0].object_frame == "obj");
  // Both keys on the same cost is an error (the VS rule is its own).
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nupdate_frame_from_trajectory = "
                  "[\"goal\"]\n" +
                  vs),
      ParseError,
      "agimus.running.visual_servoing: cost \"goal\" is also in "
      "update_frame_from_trajectory");
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.running]\nvisual_servoing = [{cost = \"goal\", "
                  "world_frame = \"a\"}]\n"),
      ParseError, "missing key \"object_frame\"");
}

TEST_CASE("OcpDefinition publish_residuals only on running") {
  CHECK_THROWS_CONTAINING(
      with_agimus("[agimus.terminal]\npublish_residuals = [\"state_reg\"]\n"),
      ParseError,
      "agimus.terminal.publish_residuals: only the running node publishes "
      "residuals");
}

TEST_CASE("OcpDefinition errors of crocoddyl-toml come through") {
  CHECK_THROWS_AS(load_text("format = 2\n"), ParseError);
}
