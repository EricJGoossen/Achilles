// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for interface/sim_config_loader.hpp.

#include "interface/sim_config_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

#include "algorithms/contact_solver/contact_solver_data.hpp"
#include "algorithms/sim_types.hpp"
#include "interface/sim_config.hpp"
#include "util/io.hpp"
#include "util/yaml.hpp"

namespace achilles::interface {

namespace {

using algorithms::Acceleration;
using algorithms::BatchOperationT;
using algorithms::Quaternion;
using algorithms::Transform;
using algorithms::Vector3;
using algorithms::Velocity;
using algorithms::contact_solver::ContactSolver;
using algorithms::contact_solver::ContactSolverSettings;

// Reads a plain N-number sequence, all or nothing: a partly given vector is
// treated as absent. Checks IsDefined() first, since any other query on a
// missing key's node throws YAML::InvalidNode rather than answering no.
//
// N: the count.
// node: the node, possibly a missing key's.
// out: (out) the numbers, when it succeeds.
// Returns: whether node is exactly N numbers.
// Example: if (!TryParseFloats(node, v)) { WarnMalformed(key, "three"); }
template <std::size_t N>
bool TryParseFloats(const YAML::Node& node, std::array<float, N>& out) {
  if (!node.IsDefined() || !node.IsSequence() || node.size() != N) {
    return false;
  }
  for (std::size_t i = 0; i < N; ++i) {
    if (!util::TryParseNumber(node[i], out[i])) {
      return false;
    }
  }
  return true;
}

// Warns that setting `key` was given but malformed, so its default stands.
//
// key: the setting's dotted name.
// expected: what it should be, e.g. "three numbers".
// Example: WarnMalformed("base_velocity.linear", "three numbers");
void WarnMalformed(const std::string& key, const char* expected) {
  util::Warning(("sim config: '" + key + "' isn't " + expected +
                 "; using its default")
                    .c_str());
}

// A three-number setting, or its fallback.
//
// node: the setting, possibly absent.
// fallback: its default.
// key: its dotted name, for the warning.
// Returns: the vector, or fallback, with a warning if malformed.
// Example: ParseVector3(node["linear"], fallback.Linear(), key + ".linear")
Vector3 ParseVector3(
    const YAML::Node& node, const Vector3& fallback, const std::string& key
) {
  std::array<float, 3> v{};
  if (!node.IsDefined()) {
    return fallback;
  }
  if (!TryParseFloats(node, v)) {
    WarnMalformed(key, "three numbers");
    return fallback;
  }
  return {BatchOperationT(v[0]), BatchOperationT(v[1]), BatchOperationT(v[2])};
}

// A [w, x, y, z] setting, or its fallback.
//
// node: the setting, possibly absent.
// fallback: its default.
// key: its dotted name, for the warning.
// Returns: the quaternion, or fallback, with a warning if malformed.
// Example: ParseQuaternion(node["rotation"], fallback.Rotation(), key)
Quaternion ParseQuaternion(
    const YAML::Node& node, const Quaternion& fallback, const std::string& key
) {
  std::array<float, 4> q{};
  if (!node.IsDefined()) {
    return fallback;
  }
  if (!TryParseFloats(node, q)) {
    WarnMalformed(key, "four numbers");
    return fallback;
  }
  return {
      BatchOperationT(q[0]),
      BatchOperationT(q[1]),
      BatchOperationT(q[2]),
      BatchOperationT(q[3])
  };
}

// A {translation, rotation} setting, or its fallback. Checks IsDefined()
// before indexing `node`, since indexing a missing key's node throws at once.
//
// node: the setting, possibly absent.
// fallback: its default.
// key: its dotted name, for warnings.
// Returns: the transform, each part its fallback where malformed.
// Example: ParseTransform(node, fallback, "world_base_transform")
Transform ParseTransform(
    const YAML::Node& node, const Transform& fallback, const std::string& key
) {
  if (!node.IsDefined()) {
    return fallback;
  }
  if (!node.IsMap()) {
    WarnMalformed(key, "a map of translation and rotation");
    return fallback;
  }
  return {
      ParseVector3(
          node["translation"], fallback.Translation(), key + ".translation"
      ),
      ParseQuaternion(node["rotation"], fallback.Rotation(), key + ".rotation")
  };
}

// An {angular, linear} velocity setting, or its fallback.
//
// node: the setting, possibly absent.
// fallback: its default.
// key: its dotted name, for warnings.
// Returns: the velocity, each part its fallback where malformed.
// Example: ParseVelocity(root["base_velocity"], d, "base_velocity")
Velocity ParseVelocity(
    const YAML::Node& node, const Velocity& fallback, const std::string& key
) {
  if (!node.IsDefined()) {
    return fallback;
  }
  if (!node.IsMap()) {
    WarnMalformed(key, "a map of angular and linear");
    return fallback;
  }
  return {
      ParseVector3(node["angular"], fallback.Angular(), key + ".angular"),
      ParseVector3(node["linear"], fallback.Linear(), key + ".linear")
  };
}

// An {angular, linear} acceleration setting, or its fallback.
//
// node: the setting, possibly absent.
// fallback: its default.
// key: its dotted name, for warnings.
// Returns: the acceleration, each part its fallback where malformed.
// Example: ParseAcceleration(root["base_acceleration"], d, "base_acceleration")
Acceleration ParseAcceleration(
    const YAML::Node& node, const Acceleration& fallback, const std::string& key
) {
  if (!node.IsDefined()) {
    return fallback;
  }
  if (!node.IsMap()) {
    WarnMalformed(key, "a map of angular and linear");
    return fallback;
  }
  return {
      ParseVector3(node["angular"], fallback.Angular(), key + ".angular"),
      ParseVector3(node["linear"], fallback.Linear(), key + ".linear")
  };
}

// A {solver, tolerance} contact solver setting, or its fallback.
//
// node: the setting, possibly absent.
// fallback: its default.
// key: its dotted name, for warnings.
// Returns: the settings, each its fallback where malformed or unknown.
// Example: ParseContactSolver(root["contact_solver"], d, "contact_solver")
ContactSolverSettings ParseContactSolver(
    const YAML::Node& node,
    const ContactSolverSettings& fallback,
    const std::string& key
) {
  if (!node.IsDefined()) {
    return fallback;
  }
  if (!node.IsMap()) {
    WarnMalformed(key, "a map of solver and tolerance");
    return fallback;
  }
  ContactSolverSettings settings = fallback;
  const YAML::Node solver = node["solver"];
  if (solver.IsDefined()) {
    const std::string name = solver.IsScalar() ? solver.Scalar() : "";
    if (name == "newton") {
      settings.solver = ContactSolver::kNewton;
    } else if (name == "cg") {
      settings.solver = ContactSolver::kCG;
    } else {
      WarnMalformed(key + ".solver", "newton or cg");
    }
  }
  const YAML::Node tolerance = node["tolerance"];
  if (tolerance.IsDefined()) {
    float value = 0.0F;
    if (util::TryParseNumber(tolerance, value)) {
      settings.tolerance = value;
    } else {
      WarnMalformed(key + ".tolerance", "a number");
    }
  }
  return settings;
}

}  // namespace

SimConfig LoadSimConfig(const std::filesystem::path& path) {
  SimConfig config = SimConfig::Default();

  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
    if (!root.IsMap()) {
      util::Warning(("sim config: " + path.string() +
                     " isn't a map of settings; using the defaults")
                        .c_str());
      return SimConfig::Default();
    }
    config.world_base_transform = ParseTransform(
        root["world_base_transform"],
        config.world_base_transform,
        "world_base_transform"
    );
    config.base_velocity = ParseVelocity(
        root["base_velocity"], config.base_velocity, "base_velocity"
    );
    config.base_acceleration = ParseAcceleration(
        root["base_acceleration"], config.base_acceleration, "base_acceleration"
    );
    config.contact_solver = ParseContactSolver(
        root["contact_solver"], config.contact_solver, "contact_solver"
    );
  } catch (const YAML::Exception& e) {
    util::Warning(
        ("sim config: couldn't read " + path.string() + "; using the defaults")
            .c_str(),
        e.what()
    );
    return SimConfig::Default();
  }

  return config;
}

}  // namespace achilles::interface
