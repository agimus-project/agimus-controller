#include "agimus_controller/ocp_definition.hpp"

#include <algorithm>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl-toml/model.hpp>
#include <crocoddyl-toml/spec.hpp>
#include <initializer_list>
#include <string_view>

#if defined(AGIMUS_CONTROLLER_WITH_COLMPC) || \
    defined(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
#include "agimus_controller_cpp/types.hpp"
#endif

namespace agimus_controller {
namespace {

using crocoddyl_toml::CostSpec;
using crocoddyl_toml::Document;
using crocoddyl_toml::KeyPath;
using crocoddyl_toml::ModelSpec;
using crocoddyl_toml::ParseError;

/// Registration point of agimus_controller_cpp's own crocoddyl-toml types
/// (ocp_files.md, "Types registered"): the generated function, idempotent.
/// Without any of the optional types, there is nothing to register.
void register_agimus_controller_types() {
#if defined(AGIMUS_CONTROLLER_WITH_COLMPC) || \
    defined(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
  agimus_controller_cpp::register_agimus_controller_cpp_types();
#endif
}

[[noreturn]] void fail(const Document& doc, const toml::node& node,
                       const KeyPath& path, const std::string& message) {
  const auto begin = node.source().begin;
  throw ParseError(doc.source.string() + ":" + std::to_string(begin.line) +
                   ":" + std::to_string(begin.column) + ": " + path.str() +
                   ": " + message);
}

const toml::table& as_table(const Document& doc, const toml::node& node,
                            const KeyPath& path) {
  if (!node.is_table()) fail(doc, node, path, "expected a table");
  return *node.as_table();
}

const toml::array& as_array(const Document& doc, const toml::node& node,
                            const KeyPath& path) {
  if (!node.is_array()) fail(doc, node, path, "expected an array");
  return *node.as_array();
}

std::string as_string(const Document& doc, const toml::node& node,
                      const KeyPath& path) {
  if (!node.is_string()) fail(doc, node, path, "expected a string");
  return node.as_string()->get();
}

void check_keys(const Document& doc, const toml::table& table,
                const KeyPath& path,
                std::initializer_list<std::string_view> known) {
  for (const auto& [key, value] : table) {
    const std::string_view name = key.str();
    if (std::find(known.begin(), known.end(), name) != known.end()) continue;
    std::string list;
    for (const auto k : known)
      list += (list.empty() ? "" : ", ") + std::string(k);
    fail(doc, value, path / name, "unknown key (known keys: " + list + ")");
  }
}

const toml::node& require(const Document& doc, const toml::table& table,
                          std::string_view key, const KeyPath& path) {
  const toml::node* node = table.get(key);
  if (node == nullptr) {
    const auto begin = table.source().begin;
    throw ParseError(doc.source.string() + ":" + std::to_string(begin.line) +
                     ":" + std::to_string(begin.column) + ": " + path.str() +
                     ": missing key \"" + std::string(key) + "\"");
  }
  return *node;
}

const ModelSpec* find_model(const Document& doc, const toml::node& at,
                            const KeyPath& path, const std::string& name) {
  const auto it = doc.models.find(name);
  if (it == doc.models.end()) {
    fail(doc, at, path, "model \"" + name + "\" is not in [models]");
  }
  return &it->second;
}

bool one_of(const std::string& type,
            std::initializer_list<std::string_view> types) {
  return std::find(types.begin(), types.end(), type) != types.end();
}

/// What a list needs from the cost it names (ocp_files.md, Rules).
enum class Rule { kUpdate, kFrame, kCollision, kVisualServoing };

const CostSpec* find_cost(const Document& doc, const ModelSpec& model,
                          const std::string& model_name, const toml::node& at,
                          const KeyPath& path, const std::string& name) {
  const auto it = model.costs.find(name);
  if (it == model.costs.end()) {
    fail(doc, at, path,
         "cost \"" + name + "\" is not in models." + model_name + ".costs");
  }
  return &it->second;
}

void check_rule(const Document& doc, const CostSpec& cost, const toml::node& at,
                const KeyPath& path, const std::string& name, Rule rule) {
  const std::string& residual = cost.residual.type;
  switch (rule) {
    case Rule::kUpdate:
      if (!one_of(residual,
                  {"state", "control", "control_grav", "frame_placement",
                   "frame_translation", "frame_rotation", "frame_velocity"})) {
        fail(doc, at, path,
             "cost \"" + name + "\" has residual type \"" + residual +
                 "\", which has no update rule");
      }
      break;
    case Rule::kFrame:
      if (!one_of(residual, {"frame_placement", "frame_translation",
                             "frame_rotation", "frame_velocity"})) {
        fail(doc, at, path,
             "cost \"" + name + "\" has residual type \"" + residual +
                 "\", which has no frame to follow");
      }
      break;
    case Rule::kVisualServoing:
      if (residual != "frame_placement") {
        fail(doc, at, path,
             "cost \"" + name + "\" has residual type \"" + residual +
                 "\", visual servoing needs \"frame_placement\"");
      }
      break;
    case Rule::kCollision:
      if (!one_of(residual, {"colmpc_distance_collision",
                             "colmpc_distance_collision2"})) {
        fail(doc, at, path,
             "cost \"" + name + "\" has residual type \"" + residual +
                 "\", which is not a collision residual");
      }
      return;  // the weight, not the activation, follows the trajectory
    default:
      break;
  }
  if (rule != Rule::kCollision && cost.activation.type != "weighted_quad") {
    fail(doc, at, path,
         "cost \"" + name + "\" has activation \"" + cost.activation.type +
             "\", an updated cost needs \"weighted_quad\"");
  }
}

std::vector<std::string> read_names(const Document& doc,
                                    const toml::table& node_table,
                                    std::string_view key,
                                    const KeyPath& node_path,
                                    const ModelSpec& model,
                                    const std::string& model_name, Rule rule) {
  std::vector<std::string> names;
  const toml::node* node = node_table.get(key);
  if (node == nullptr) return names;
  const KeyPath path = node_path / key;
  const toml::array& array = as_array(doc, *node, path);
  for (std::size_t i = 0; i < array.size(); ++i) {
    const KeyPath item = path[i];
    std::string name = as_string(doc, array[i], item);
    const CostSpec* cost =
        find_cost(doc, model, model_name, array[i], item, name);
    check_rule(doc, *cost, array[i], item, name, rule);
    names.push_back(std::move(name));
  }
  return names;
}

NodeDefinition read_node(const Document& doc, const toml::table& agimus,
                         std::string_view node_name, const ModelSpec& model,
                         const std::string& model_name) {
  NodeDefinition node;
  const toml::node* entry = agimus.get(node_name);
  if (entry == nullptr) return node;
  const KeyPath path = KeyPath() / "agimus" / node_name;
  const toml::table& table = as_table(doc, *entry, path);
  check_keys(doc, table, path,
             {"update", "update_frame_from_trajectory",
              "collision_weight_from_trajectory", "publish_residuals",
              "visual_servoing"});

  node.update =
      read_names(doc, table, "update", path, model, model_name, Rule::kUpdate);
  node.update_frame_from_trajectory =
      read_names(doc, table, "update_frame_from_trajectory", path, model,
                 model_name, Rule::kFrame);
  node.collision_weight_from_trajectory =
      read_names(doc, table, "collision_weight_from_trajectory", path, model,
                 model_name, Rule::kCollision);

  if (const toml::node* publish = table.get("publish_residuals")) {
    if (node_name != "running") {
      fail(doc, *publish, path / "publish_residuals",
           "only the running node publishes residuals");
    }
    // A residual is published as it is: no rule applies to its type.
    const KeyPath key_path = path / "publish_residuals";
    const toml::array& array = as_array(doc, *publish, key_path);
    for (std::size_t i = 0; i < array.size(); ++i) {
      std::string name = as_string(doc, array[i], key_path[i]);
      find_cost(doc, model, model_name, array[i], key_path[i], name);
      node.publish_residuals.push_back(std::move(name));
    }
  }

  if (const toml::node* vs = table.get("visual_servoing")) {
    const KeyPath vs_path = path / "visual_servoing";
    const toml::array& array = as_array(doc, *vs, vs_path);
    for (std::size_t i = 0; i < array.size(); ++i) {
      const KeyPath item = vs_path[i];
      const toml::table& t = as_table(doc, array[i], item);
      check_keys(doc, t, item, {"cost", "world_frame", "object_frame"});
      VisualServoingSpec spec;
      spec.cost = as_string(doc, require(doc, t, "cost", item), item / "cost");
      spec.world_frame = as_string(doc, require(doc, t, "world_frame", item),
                                   item / "world_frame");
      spec.object_frame = as_string(doc, require(doc, t, "object_frame", item),
                                    item / "object_frame");
      const toml::node& cost_node = *t.get("cost");
      const CostSpec* cost = find_cost(doc, model, model_name, cost_node,
                                       item / "cost", spec.cost);
      check_rule(doc, *cost, cost_node, item / "cost", spec.cost,
                 Rule::kVisualServoing);
      node.visual_servoing.push_back(std::move(spec));
    }
  }

  // visual_servoing has its own rule: also following the frame is an error.
  for (const auto& spec : node.visual_servoing) {
    const auto& frame = node.update_frame_from_trajectory;
    if (std::find(frame.begin(), frame.end(), spec.cost) != frame.end()) {
      fail(
          doc, *table.get("visual_servoing"), path / "visual_servoing",
          "cost \"" + spec.cost + "\" is also in update_frame_from_trajectory");
    }
  }
  return node;
}

OcpDefinition parse_agimus_table(const Document& doc) {
  const KeyPath root = KeyPath() / "agimus";
  const toml::node* node = doc.extra.get("agimus");
  if (node == nullptr) {
    throw ParseError(doc.source.string() + ": agimus: missing [agimus] table");
  }
  const toml::table& agimus = as_table(doc, *node, root);
  check_keys(doc, agimus, root,
             {"running_model", "terminal_model", "running", "terminal",
              "rolling_buffer"});

  OcpDefinition def;
  def.running_model = as_string(
      doc, require(doc, agimus, "running_model", root), root / "running_model");
  def.terminal_model =
      as_string(doc, require(doc, agimus, "terminal_model", root),
                root / "terminal_model");
  const ModelSpec& running =
      *find_model(doc, *agimus.get("running_model"), root / "running_model",
                  def.running_model);
  const ModelSpec& terminal =
      *find_model(doc, *agimus.get("terminal_model"), root / "terminal_model",
                  def.terminal_model);
  def.running = read_node(doc, agimus, "running", running, def.running_model);
  def.terminal =
      read_node(doc, agimus, "terminal", terminal, def.terminal_model);
  if (const toml::node* rolling = agimus.get("rolling_buffer")) {
    if (!rolling->is_boolean()) {
      fail(doc, *rolling, root / "rolling_buffer", "expected a boolean");
    }
    def.rolling_buffer = rolling->as_boolean()->get();
  }
  return def;
}

}  // namespace

OcpFile load_ocp_file(const std::filesystem::path& path) {
  register_agimus_controller_types();
  OcpFile file;
  file.document = crocoddyl_toml::load_file(path);
  file.definition = parse_agimus_table(file.document);
  return file;
}

}  // namespace agimus_controller
