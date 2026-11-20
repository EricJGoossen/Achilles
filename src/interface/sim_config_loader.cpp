// Definitions for interface/sim_config_loader.hpp.

#include "interface/sim_config_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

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

// Falls back wholesale, not component-by-component, if `node` isn't a
// plain N-element numeric sequence -- SimConfig's fields are small,
// all-or-nothing vectors/quaternions, so a partially-specified one is
// treated the same as an absent one. Keeps this loader flat: no recursion,
// just one fixed-size pass per field.
//
// IsDefined() must be checked before anything else: a Node produced by
// indexing a missing map key (e.g. node["rotation"] when "rotation" isn't
// present) reports IsDefined() == false safely, but calling almost any
// other query on it -- IsSequence(), size(), even operator[] again --
// throws YAML::InvalidNode instead of just answering "no". Since every
// field in this file is optional, that would turn "the user only wrote
// some of it" into a crash instead of a per-field fallback.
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
void WarnMalformed(const std::string& key, const char* expected) {
  util::Warning(("sim config: '" + key + "' isn't " + expected +
                 "; using its default")
                    .c_str());
}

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

// Guards IsDefined() before indexing `node` at all -- unlike TryParseFloats
// above (which only ever reads a node it was handed), this one calls
// node["translation"]/node["rotation"] itself. Indexing into a node that's
// already invalid (e.g. world_base_transform absent entirely, so `node`
// itself came from a failed lookup one level up) throws immediately at the
// `[]` call, before TryParseFloats ever gets a chance to say no.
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
