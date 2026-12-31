// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for interface/archetype_loader.hpp.

#include "interface/archetype_loader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <iterator>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "domain/archetype/archetype.hpp"
#include "domain/geometry/mesh_library.hpp"
#include "domain/geometry/visual_shape.hpp"
#include "domain/layout/joint_records.hpp"
#include "interface/mesh_loader.hpp"
#include "util/yaml.hpp"

// -- .arow format --
//
// Each .arow file (plain YAML; the extension is only a naming convention)
// describes exactly one archetype:
//
//   archetype: wheel        # this archetype's name, unique across the
//                            # whole included set
//   copies: 4                # optional, default 1 -- how many instances
//   attach:                  # omit only on the single root archetype
//     archetype: chassis      # another archetype's name (declared here or
//                              # pulled in via includes)
//     joint: axle_mount        # a joint name within ONE instance of it
//   includes:                # optional -- other .arow files this one
//     - chassis.arow           # references; paths are relative to this
//                               # file's own directory, loaded recursively
//   joints:
//     - name: hub
//       parent: null           # omitted/null = this joint's own local root
//       fields:
//         joint_subspace: [0, 0, 1, 0, 0, 0]
//         fixed_joint_transform: {translation: [0, 0, 0], rotation: [0, 0, 0,
//         1]}
//         ...
//       visual_mesh: hub.obj  # optional -- the mesh it's drawn as, given in
//                              # place of a `visual_shape` field
//
// A field's value can be a flat sequence or an arbitrarily nested
// sequence/mapping of scalars (mappings flattened in key order, the same
// tolerance yaml-cpp itself gives node iteration) -- every scalar leaf
// found is appended, in encounter order, to that field's flat value list.
// Nothing here knows what shape any particular field "should" have; it's
// on whoever writes the .arow file to give a field's leaves in the same
// order its bound Assembler flattens to (see domain::JointField's
// own comment, domain/archetype/archetype.hpp) -- the loader stays generic on
// purpose, so a brand new field needs no change here.
//
// A .arow file can instead declare one sensor, attached to a joint the same
// way an archetype is, and pulled in through `includes` like any other
// file -- so a sensor can live in its own file and be dropped into a robot:
//
//   sensor: body_pose        # its name, unique across sensors and actuators
//   kind: world_transform     # a registered sensor kind's name
//   attach:
//     archetype: balancer      # the archetype it's mounted on
//     joint: body               # a joint name within it
//   config:                   # optional -- the kind's settings, each a
//     period: 0.01              # number or list of numbers
//
// Every instance of the archetype it's attached to gets one (instance i of
// the sensor is mounted on instance i of the archetype). Which kinds exist,
// and which settings each takes, isn't the loader's business: it records
// them on the archetype (domain::JointAttachment) for whatever hosts
// the sensors to check.
//
// An actuator is declared the same way, and its `axis` says which direction
// it acts along, in the joint's own frame:
//
//   actuator: elbow_motor     # its name, unique like a sensor's
//   kind: angular              # angular (a torque) or linear (a force)
//   attach:
//     archetype: arm
//     joint: elbow
//   config:
//     axis: [1, 0, 0]
//
// Every instance of the archetype gets one here too, and checking the kind
// and the axis is likewise left to whatever hosts them (see
// interface/attachments.hpp).
//
// A field must be given on either every joint of an archetype or none of
// them (no partial coverage -- see BuildFields below). Every copy of an
// archetype shares a joint's field value, unless the value is written
// {per_copy: [v_0, v_1, ...]}: then copy i gets v_i. Sibling bodies that
// differ only in their values (the rollers around a wheel) can so be one
// archetype's copies, and share SIMD lanes.
//
// Every joint is non-static: Ordering has no notion of a static joint.

namespace achilles::interface {

using domain::archetype::Archetype;

namespace {

// One joint as its .arow gives it: each field's raw per-leaf values for one
// instance, in parse order, broadcast across the archetype's copies when the
// real domain::JointField is built (BuildFields).
// Example: ParsedJoint joint = ParseJoint(joint_node, parsed);
struct ParsedJoint {
  std::string name;         // unique within its archetype
  std::string parent_name;  // empty => this joint is its archetype's root
  // Each field's name and flat values: one list every copy shares, or one per
  // copy ({per_copy: [...]}).
  std::vector<std::pair<std::string, std::vector<std::vector<double>>>> fields;
};

// A sensor or an actuator, as its file declares it: the two are declared the
// same way.
// Example: ParsedAttachment parsed = ParseAttachment(doc, path, "sensor");
struct ParsedAttachment {
  std::string name;              // unique across the scene
  std::string kind;              // the kind's kListName
  std::string attach_archetype;  // the archetype it's on
  std::string attach_joint;      // the joint it's on
  // Each setting's name and flat values.
  std::vector<std::pair<std::string, std::vector<double>>> config;
  std::string source_file;  // for error messages only
  std::string key;          // "sensor" or "actuator"
};

// One archetype as its .arow gives it, before the tree is placed.
// Example: archetypes.emplace(parsed.name, std::move(parsed));
struct ParsedArchetype {
  std::string name;                 // unique across the scene
  std::size_t copies = 1;           // instances of it
  bool has_attach = false;          // false only for the root
  std::string attach_archetype;     // the archetype it attaches to
  std::string attach_joint;         // the joint it attaches to
  std::vector<ParsedJoint> joints;  // in file order
  std::string source_file;          // for error messages only
};

// Throws for a bad .arow, naming the file.
//
// file: the file at fault.
// message: what's wrong.
// Throws: ArchetypeLoadError, always.
// Example: Fail(path.string(), "could not be opened.");
[[noreturn]] void Fail(const std::string& file, const std::string& message) {
  throw ArchetypeLoadError(file + ": " + message);
}

// One field value as a number: a number, or true/false as 1/0.
//
// node: the scalar node.
// file: its file, for the message.
// Returns: the number.
// Throws: ArchetypeLoadError for anything else.
// Example: out.push_back(ParseScalar(node, file));
double ParseScalar(const YAML::Node& node, const std::string& file) {
  double as_double = 0.0;
  if (util::TryParseNumber(node, as_double)) {
    return as_double;
  }
  if (node.IsScalar()) {
    const std::string& raw = node.Scalar();
    if (raw == "true") {
      return 1.0;
    }
    if (raw == "false") {
      return 0.0;
    }
  }
  Fail(file, "field value '" + node.Scalar() + "' is not a number or boolean.");
}

// Appends a field value's numbers in order: sequences in order, mappings in
// key order, scalars as themselves.
//
// node: the field value.
// file: its file, for the message.
// out: (out) the flat values, appended to.
// Throws: ArchetypeLoadError for a value that isn't numbers, booleans,
// sequences or mappings.
// Example: FlattenNode(field_entry.second, parsed.source_file, values);
void FlattenNode(
    const YAML::Node& node, const std::string& file, std::vector<double>& out
) {
  if (node.IsSequence()) {
    for (const auto& child : node) {
      FlattenNode(child, file, out);
    }
  } else if (node.IsMap()) {
    for (const auto& entry : node) {
      FlattenNode(entry.second, file, out);
    }
  } else if (node.IsScalar()) {
    out.push_back(ParseScalar(node, file));
  } else {
    Fail(
        file, "a field value must be a number, boolean, sequence, or mapping."
    );
  }
}

// An include's path, relative to the including file's directory.
//
// including_file: the file with the `includes` entry.
// include: the entry.
// Returns: the normalized path.
// Example: auto path = ResolveInclude(path, include.as<std::string>());
std::filesystem::path ResolveInclude(
    const std::filesystem::path& including_file, const std::string& include
) {
  std::filesystem::path base = including_file.parent_path();
  return (base / include).lexically_normal();
}

// A file's YAML document.
//
// path: the file.
// Returns: the document.
// Throws: ArchetypeLoadError for an unreadable file or a syntax error.
// Example: YAML::Node doc = LoadYamlFile(path);
YAML::Node LoadYamlFile(const std::filesystem::path& path) {
  try {
    return YAML::LoadFile(path.string());
  } catch (const YAML::BadFile&) {
    Fail(path.string(), "could not be opened.");
  } catch (const YAML::Exception& e) {
    Fail(path.string(), std::string("YAML syntax error: ") + e.what());
  }
}

// An archetype's `copies`, 1 when absent.
//
// doc: the archetype's document.
// parsed: the archetype so far, for the message.
// Returns: the copy count.
// Throws: ArchetypeLoadError for 0 copies.
// Example: parsed.copies = ParseCopies(doc, parsed);
std::size_t ParseCopies(const YAML::Node& doc, const ParsedArchetype& parsed) {
  YAML::Node copies = doc["copies"];
  if (!copies) {
    return 1;
  }
  auto count = copies.as<std::size_t>();
  if (count == 0) {
    Fail(
        parsed.source_file,
        "archetype '" + parsed.name + "': copies must be >= 1."
    );
  }
  return count;
}

// A field's values: one list every copy shares, or, for a value written
// {per_copy: [v_0, v_1, ...]}, one list per copy, in copy order.
//
// node: the field's value.
// parsed: the archetype so far, for its copies and error messages.
// where: the joint and field, for error messages.
// Returns: one flat list, or one per copy.
// Throws: ArchetypeLoadError for a per_copy list without exactly one value per
//   copy, or a value that isn't numbers.
// Example: ParseFieldValues(entry.second, parsed, "spin.joint_position")
std::vector<std::vector<double>> ParseFieldValues(
    const YAML::Node& node,
    const ParsedArchetype& parsed,
    const std::string& where
) {
  std::vector<std::vector<double>> result;
  if (node.IsMap() && node.size() == 1 && node["per_copy"]) {
    YAML::Node per_copy = node["per_copy"];
    if (!per_copy.IsSequence() || per_copy.size() != parsed.copies) {
      Fail(
          parsed.source_file,
          "archetype '" + parsed.name + "': '" + where +
              "' per_copy must list one value for each of its " +
              std::to_string(parsed.copies) + " copies."
      );
    }
    for (const auto& copy : per_copy) {
      std::vector<double> values;
      FlattenNode(copy, parsed.source_file, values);
      result.push_back(std::move(values));
    }
    return result;
  }
  std::vector<double> values;
  FlattenNode(node, parsed.source_file, values);
  result.push_back(std::move(values));
  return result;
}

// Reads an archetype's `attach` target, if it has one.
//
// doc: the archetype's document.
// parsed: (out) the archetype, given its attach target.
// Throws: ArchetypeLoadError when `attach` lacks `archetype` or `joint`.
// Example: ParseAttach(doc, parsed);
void ParseAttach(const YAML::Node& doc, ParsedArchetype& parsed) {
  YAML::Node attach = doc["attach"];
  if (!attach) {
    return;
  }
  YAML::Node attach_archetype = attach["archetype"];
  YAML::Node attach_joint = attach["joint"];
  if (!attach_archetype || !attach_joint) {
    Fail(
        parsed.source_file,
        "archetype '" + parsed.name +
            "': attach must have both 'archetype' and 'joint'."
    );
  }
  parsed.has_attach = true;
  parsed.attach_archetype = attach_archetype.as<std::string>();
  parsed.attach_joint = attach_joint.as<std::string>();
}

// The visual_shape code of a joint's `visual_mesh`, loading the mesh.
//
// node: the `visual_mesh` value, a path relative to the archetype's file.
// joint: the joint, with its fields.
// parsed: the archetype, for its file and the message.
// Returns: the code.
// Throws: ArchetypeLoadError for a bad mesh file, a `visual_shape` as well,
// no `visual_extents`, or more meshes than the library holds.
// Example: float code = ParseVisualMesh(mesh_node, joint, parsed);
float ParseVisualMesh(
    const YAML::Node& node,
    const ParsedJoint& joint,
    const ParsedArchetype& parsed
) {
  const std::string where =
      "archetype '" + parsed.name + "': joint '" + joint.name + "': ";
  const auto has_field = [&joint](std::string_view name) {
    return std::any_of(
        joint.fields.begin(),
        joint.fields.end(),
        [name](const auto& entry) { return entry.first == name; }
    );
  };
  if (has_field("visual_shape")) {
    Fail(
        parsed.source_file,
        where + "give 'visual_mesh' or a 'visual_shape' field, not both."
    );
  }
  if (!has_field("visual_extents")) {
    Fail(
        parsed.source_file,
        where + "'visual_mesh' needs a 'visual_extents' field, its scale."
    );
  }
  const std::filesystem::path path =
      ResolveInclude(parsed.source_file, node.as<std::string>());
  auto& library = domain::geometry::MeshLibrary::Get();
  try {
    domain::geometry::TriangleMesh mesh = LoadMesh(path);
    if (library.IsFull()) {
      Fail(parsed.source_file, where + "too many meshes loaded.");
    }
    return domain::geometry::MeshCode(
        library.Add(path.string(), std::move(mesh))
    );
  } catch (const MeshLoadError& e) {
    Fail(parsed.source_file, where + e.what());
  }
}

// One entry of an archetype's `joints`.
//
// joint_node: the entry.
// parsed: the archetype, for the message.
// Returns: the joint.
// Throws: ArchetypeLoadError for a joint with no name, a bad field value or a
// bad mesh.
// Example: result.push_back(ParseJoint(joint_node, parsed));
ParsedJoint ParseJoint(
    const YAML::Node& joint_node, const ParsedArchetype& parsed
) {
  ParsedJoint joint;
  YAML::Node joint_name = joint_node["name"];
  if (!joint_name) {
    Fail(
        parsed.source_file,
        "archetype '" + parsed.name + "': a joint is missing 'name'."
    );
  }
  joint.name = joint_name.as<std::string>();
  if (YAML::Node parent = joint_node["parent"]; parent && !parent.IsNull()) {
    joint.parent_name = parent.as<std::string>();
  }
  if (YAML::Node fields = joint_node["fields"]; fields && fields.IsMap()) {
    for (const auto& field_entry : fields) {
      const auto field_name = field_entry.first.as<std::string>();
      joint.fields.emplace_back(
          field_name,
          ParseFieldValues(
              field_entry.second, parsed, joint.name + "." + field_name
          )
      );
    }
  }
  if (YAML::Node mesh = joint_node["visual_mesh"]) {
    const float code = ParseVisualMesh(mesh, joint, parsed);
    joint.fields.emplace_back(
        "visual_shape",
        std::vector<std::vector<double>>{std::vector<double>{code}}
    );
  }
  return joint;
}

// Every entry of an archetype's `joints`.
//
// doc: the archetype's document.
// parsed: the archetype, for the message.
// Returns: the joints, in file order.
// Throws: ArchetypeLoadError for no joints, or a bad joint.
// Example: parsed.joints = ParseJoints(doc, parsed);
std::vector<ParsedJoint> ParseJoints(
    const YAML::Node& doc, const ParsedArchetype& parsed
) {
  YAML::Node joints = doc["joints"];
  if (!joints || !joints.IsSequence() || joints.size() == 0) {
    Fail(
        parsed.source_file,
        "archetype '" + parsed.name + "': must declare at least one joint."
    );
  }
  std::vector<ParsedJoint> result;
  result.reserve(joints.size());
  for (const auto& joint_node : joints) {
    result.push_back(ParseJoint(joint_node, parsed));
  }
  return result;
}

// Declared here, defined below: ProcessIncludes and it recurse into each
// other.
void ParseArchetypeFile(
    const std::filesystem::path& path,
    std::unordered_map<std::string, ParsedArchetype>& archetypes,
    std::vector<ParsedAttachment>& attachments,
    std::unordered_set<std::string>& in_progress_files
);

// Parses every file a document `includes`.
//
// doc: the including document.
// path: its file.
// archetypes: (out) every archetype parsed, added to.
// attachments: (out) every attachment parsed, added to.
// in_progress_files: (out) the files being parsed, for cycle detection.
// Throws: ArchetypeLoadError for any bad included file.
// Example: ProcessIncludes(doc, path, archetypes, attachments, in_progress);
void ProcessIncludes(
    const YAML::Node& doc,
    const std::filesystem::path& path,
    std::unordered_map<std::string, ParsedArchetype>& archetypes,
    std::vector<ParsedAttachment>& attachments,
    std::unordered_set<std::string>& in_progress_files
) {
  YAML::Node includes = doc["includes"];
  if (!includes || !includes.IsSequence()) {
    return;
  }
  for (const auto& include : includes) {
    ParseArchetypeFile(
        ResolveInclude(path, include.as<std::string>()),
        archetypes,
        attachments,
        in_progress_files
    );
  }
}

// A sensor or actuator file's body: its name, kind, attach target and
// settings.
//
// doc: the file's document.
// path: the file.
// what: the key declaring it, "sensor" or "actuator".
// Returns: the attachment.
// Throws: ArchetypeLoadError for a missing kind or attach target.
// Example: ParsedAttachment parsed = ParseAttachment(doc, path, what);
ParsedAttachment ParseAttachment(
    const YAML::Node& doc,
    const std::filesystem::path& path,
    const std::string& what
) {
  ParsedAttachment parsed;
  parsed.key = what;
  parsed.name = doc[what].as<std::string>();
  parsed.source_file = path.string();
  YAML::Node kind = doc["kind"];
  if (!kind || !kind.IsScalar()) {
    Fail(
        parsed.source_file,
        what + " '" + parsed.name + "': missing required 'kind: <name>'."
    );
  }
  parsed.kind = kind.as<std::string>();
  YAML::Node attach = doc["attach"];
  if (!attach || !attach["archetype"] || !attach["joint"]) {
    Fail(
        parsed.source_file,
        what + " '" + parsed.name +
            "': attach with both 'archetype' and 'joint' is required."
    );
  }
  parsed.attach_archetype = attach["archetype"].as<std::string>();
  parsed.attach_joint = attach["joint"].as<std::string>();
  if (YAML::Node config = doc["config"]; config && config.IsMap()) {
    for (const auto& entry : config) {
      std::vector<double> values;
      FlattenNode(entry.second, parsed.source_file, values);
      parsed.config.emplace_back(
          entry.first.as<std::string>(), std::move(values)
      );
    }
  }
  return parsed;
}

// Parses a sensor or actuator file onto `attachments`, whose names must stay
// unique.
//
// doc: the file's document.
// path: the file.
// what: the key declaring it, "sensor" or "actuator".
// attachments: (out) every attachment, appended to.
// Throws: ArchetypeLoadError for a bad file or a duplicate name.
// Example: AddAttachment(doc, path, "sensor", attachments);
void AddAttachment(
    const YAML::Node& doc,
    const std::filesystem::path& path,
    const std::string& what,
    std::vector<ParsedAttachment>& attachments
) {
  ParsedAttachment parsed = ParseAttachment(doc, path, what);
  for (const ParsedAttachment& other : attachments) {
    if (other.name == parsed.name) {
      Fail(
          parsed.source_file,
          what + " name '" + parsed.name + "' also declared in " +
              other.source_file +
              " -- sensor and actuator names must be unique."
      );
    }
  }
  attachments.push_back(std::move(parsed));
}

// Parses one .arow file, after everything it includes: a sensor, an actuator
// or an archetype.
//
// path: the file.
// archetypes: (out) every archetype parsed, added to.
// attachments: (out) every attachment parsed, added to.
// in_progress_files: (out) the files being parsed, for cycle detection.
// Throws: ArchetypeLoadError for an include cycle, a missing `archetype` key,
// a duplicate archetype name, or any bad content.
// Example: ParseArchetypeFile(root_file, parsed, attachments, in_progress);
void ParseArchetypeFile(
    const std::filesystem::path& path,
    std::unordered_map<std::string, ParsedArchetype>& archetypes,
    std::vector<ParsedAttachment>& attachments,
    std::unordered_set<std::string>& in_progress_files
) {
  std::string canonical = std::filesystem::weakly_canonical(path).string();
  if (!in_progress_files.insert(canonical).second) {
    Fail(
        path.string(),
        "include cycle -- this file (transitively) includes itself."
    );
  }

  YAML::Node doc = LoadYamlFile(path);
  ProcessIncludes(doc, path, archetypes, attachments, in_progress_files);

  if (doc["sensor"]) {
    AddAttachment(doc, path, "sensor", attachments);
    in_progress_files.erase(canonical);
    return;
  }
  if (doc["actuator"]) {
    AddAttachment(doc, path, "actuator", attachments);
    in_progress_files.erase(canonical);
    return;
  }

  YAML::Node name_node = doc["archetype"];
  if (!name_node || !name_node.IsScalar()) {
    Fail(path.string(), "missing required top-level 'archetype: <name>' key.");
  }
  ParsedArchetype parsed;
  parsed.name = name_node.as<std::string>();
  parsed.source_file = path.string();
  parsed.copies = ParseCopies(doc, parsed);
  ParseAttach(doc, parsed);
  parsed.joints = ParseJoints(doc, parsed);

  if (auto it = archetypes.find(parsed.name); it != archetypes.end()) {
    Fail(
        parsed.source_file,
        "archetype name '" + parsed.name + "' also declared in " +
            it->second.source_file + " -- archetype names must be unique."
    );
  }
  archetypes.emplace(parsed.name, std::move(parsed));
  in_progress_files.erase(canonical);
}

// A joint's index within its archetype.
//
// archetype: the archetype.
// name: the joint's name.
// Returns: the index.
// Throws: ArchetypeLoadError for no joint of that name.
// Example: std::size_t joint = LocalJointIndex(target, entry.attach_joint);
std::size_t LocalJointIndex(
    const ParsedArchetype& archetype, const std::string& name
) {
  for (std::size_t i = 0; i < archetype.joints.size(); ++i) {
    if (archetype.joints[i].name == name) {
      return i;
    }
  }
  Fail(
      archetype.source_file,
      "archetype '" + archetype.name + "': no joint named '" + name + "'."
  );
}

// Resolves every joint's parent to a local index, or kNoParent, checking they
// form a single tree: one local root, every joint reachable.
//
// archetype: the archetype.
// Returns: each joint's parent.
// Throws: ArchetypeLoadError for an unknown parent, a self-parent, not one
// root, or an unreachable joint.
// Example: auto parents = BuildTreeStructure(archetype);
std::vector<std::size_t> BuildTreeStructure(const ParsedArchetype& archetype) {
  std::size_t n = archetype.joints.size();
  std::vector<std::size_t> parents(n, domain::layout::kNoParent);
  std::vector<std::vector<std::size_t>> children(n);
  std::size_t root_count = 0;

  for (std::size_t i = 0; i < n; ++i) {
    const std::string& parent_name = archetype.joints[i].parent_name;
    if (parent_name.empty()) {
      ++root_count;
      continue;
    }
    std::size_t parent_index = LocalJointIndex(archetype, parent_name);
    if (parent_index == i) {
      Fail(
          archetype.source_file,
          "archetype '" + archetype.name + "': joint '" +
              archetype.joints[i].name + "' names itself as its own parent."
      );
    }
    parents[i] = parent_index;
    children[parent_index].push_back(i);
  }

  if (root_count != 1) {
    Fail(
        archetype.source_file,
        "archetype '" + archetype.name +
            "': must have exactly one joint with "
            "no parent (found " +
            std::to_string(root_count) + ")."
    );
  }

  std::size_t local_root = std::distance(
      parents.begin(),
      std::find(parents.begin(), parents.end(), domain::layout::kNoParent)
  );
  std::vector<bool> visited(n, false);
  std::vector<std::size_t> frontier = {local_root};
  std::size_t visited_count = 0;
  while (!frontier.empty()) {
    std::vector<std::size_t> next;
    for (std::size_t node : frontier) {
      if (visited[node]) {
        continue;
      }
      visited[node] = true;
      ++visited_count;
      for (std::size_t child : children[node]) {
        next.push_back(child);
      }
    }
    frontier = std::move(next);
  }
  if (visited_count != n) {
    Fail(
        archetype.source_file,
        "archetype '" + archetype.name +
            "': joints do not form a single tree (a joint's parent chain "
            "cycles back on itself, or names an unreachable structure)."
    );
  }

  return parents;
}

// A joint's value lists for one field, checked against the field's leaf count.
//
// archetype: the archetype.
// joint: the joint.
// field_name: the field.
// scalars_per_leaf: (in/out) the field's leaf count, or 0 to set it from the
//   first list.
// Returns: one list every copy shares, or one per copy.
// Throws: ArchetypeLoadError if the joint lacks the field, or a list has
//   another leaf count.
// Example: JointFieldValues(archetype, joint, "mass", scalars_per_leaf)
const std::vector<std::vector<double>>& JointFieldValues(
    const ParsedArchetype& archetype,
    const ParsedJoint& joint,
    const std::string& field_name,
    std::size_t& scalars_per_leaf
) {
  auto it = std::find_if(
      joint.fields.begin(),
      joint.fields.end(),
      [&](const auto& entry) { return entry.first == field_name; }
  );
  if (it == joint.fields.end()) {
    Fail(
        archetype.source_file,
        "archetype '" + archetype.name + "': field '" + field_name +
            "' is declared on some joints but not joint '" + joint.name + "'."
    );
  }
  for (const std::vector<double>& copy_values : it->second) {
    if (scalars_per_leaf == 0) {
      scalars_per_leaf = copy_values.size();
    } else if (copy_values.size() != scalars_per_leaf) {
      Fail(
          archetype.source_file,
          "archetype '" + archetype.name + "': field '" + field_name +
              "' has " + std::to_string(copy_values.size()) +
              " values on joint '" + joint.name + "' but " +
              std::to_string(scalars_per_leaf) + " elsewhere."
      );
    }
  }
  return it->second;
}

// Every field of an archetype, each joint's values repeated across its copies,
// or each copy's own. A field must be on every joint or none, with one leaf
// count, since partial coverage would leave slots with no source.
//
// archetype: the archetype.
// Returns: the fields, in the order first declared.
// Throws: ArchetypeLoadError for partial coverage or a leaf count mismatch.
// Example: archetype.fields = BuildFields(parsed);
std::vector<domain::layout::JointField> BuildFields(
    const ParsedArchetype& archetype
) {
  // Every field any joint declares, in the order first declared -- not just
  // the first joint's, or a field it lacks would be dropped from every
  // joint without a word.
  std::vector<std::string> field_order;
  for (const ParsedJoint& joint : archetype.joints) {
    for (const auto& [name, values] : joint.fields) {
      if (std::find(field_order.begin(), field_order.end(), name) ==
          field_order.end()) {
        field_order.push_back(name);
      }
    }
  }

  std::vector<domain::layout::JointField> result;
  for (const std::string& field_name : field_order) {
    // Each joint's value lists for this field: one shared, or one per copy.
    std::vector<const std::vector<std::vector<double>>*> joint_values;
    joint_values.reserve(archetype.joints.size());
    std::size_t scalars_per_leaf = 0;
    for (const ParsedJoint& joint : archetype.joints) {
      joint_values.push_back(
          &JointFieldValues(archetype, joint, field_name, scalars_per_leaf)
      );
    }

    // Instance-major, then joint, then leaf: a shared list repeats for every
    // copy, a per_copy list gives copy i its own.
    std::vector<double> values;
    values.reserve(
        scalars_per_leaf * archetype.joints.size() * archetype.copies
    );
    for (std::size_t instance = 0; instance < archetype.copies; ++instance) {
      for (const auto* lists : joint_values) {
        const std::vector<double>& copy_values =
            lists->size() == 1 ? lists->front() : (*lists)[instance];
        values.insert(values.end(), copy_values.begin(), copy_values.end());
      }
    }
    result.push_back(domain::layout::JointField{
        field_name, scalars_per_leaf, std::move(values)
    });
  }
  return result;
}

// The archetypes in depth-first placement order, root first, checking the
// attach graph is a tree: one root of one copy, every attach target loaded,
// no cycle.
//
// archetypes: every archetype parsed.
// Returns: their names, in order.
// Throws: ArchetypeLoadError when the graph isn't such a tree.
// Example: std::vector<std::string> order = DepthFirstOrder(parsed);
std::vector<std::string> DepthFirstOrder(
    const std::unordered_map<std::string, ParsedArchetype>& archetypes
) {
  const ParsedArchetype* root = nullptr;
  for (const auto& [name, archetype] : archetypes) {
    if (!archetype.has_attach) {
      if (root != nullptr) {
        Fail(
            archetype.source_file,
            "archetype '" + archetype.name + "' has no 'attach', but '" +
                root->name + "' (" + root->source_file +
                ") already claims to be the root -- exactly one archetype "
                "may omit attach."
        );
      }
      root = &archetype;
    }
  }
  if (root == nullptr) {
    Fail(
        "<root file>",
        "no archetype without 'attach' was found -- exactly one root is "
        "required."
    );
  }
  if (root->copies > 1) {
    Fail(
        root->source_file,
        "root archetype '" + root->name + "' has copies = " +
            std::to_string(root->copies) + " -- the root must not be repeated."
    );
  }

  std::unordered_map<std::string, std::vector<std::string>> children_of;
  for (const auto& [name, archetype] : archetypes) {
    if (!archetype.has_attach) {
      continue;
    }
    auto target = archetypes.find(archetype.attach_archetype);
    if (target == archetypes.end()) {
      Fail(
          archetype.source_file,
          "archetype '" + archetype.name + "': attach.archetype '" +
              archetype.attach_archetype +
              "' was never declared (missing an "
              "'includes' entry?)."
      );
    }
    children_of[archetype.attach_archetype].push_back(name);
  }

  // No separate cycle check needed here: children_of is built from each
  // non-root archetype contributing exactly one entry, under its own one
  // attach.archetype -- so no name can ever appear as a child of two
  // different parents, and this DFS can never push (or visit) the same
  // name twice. A cycle among non-root archetypes (each only reachable
  // from another member of the same cycle, never from the real root) just
  // means those archetypes never get pushed at all, caught below by the
  // same "not every archetype is reachable" check that catches a plain
  // dangling attach target too.
  std::vector<std::string> order;
  std::vector<std::string> stack = {root->name};
  while (!stack.empty()) {
    std::string current = stack.back();
    stack.pop_back();
    order.push_back(current);
    if (auto it = children_of.find(current); it != children_of.end()) {
      for (const std::string& child : it->second) {
        stack.push_back(child);
      }
    }
  }
  if (order.size() != archetypes.size()) {
    Fail(
        root->source_file,
        "not every loaded archetype is reachable from the root '" + root->name +
            "' through attach -- check every non-root archetype's "
            "attach.archetype "
            "for a cycle or a typo."
    );
  }
  return order;
}

}  // namespace

namespace {

// Every attachment, on the archetype it's attached to, in load order.
//
// parsed: every archetype parsed.
// attachments: every attachment parsed.
// Returns: the attachments, by archetype name.
// Throws: ArchetypeLoadError for an attachment on an unknown archetype or
// joint.
// Example: auto by_archetype = ByArchetype(parsed, attachments);
std::unordered_map<std::string, std::vector<domain::layout::JointAttachment>>
ByArchetype(
    const std::unordered_map<std::string, ParsedArchetype>& parsed,
    const std::vector<ParsedAttachment>& attachments
) {
  std::unordered_map<std::string, std::vector<domain::layout::JointAttachment>>
      result;
  for (const ParsedAttachment& entry : attachments) {
    auto target = parsed.find(entry.attach_archetype);
    if (target == parsed.end()) {
      Fail(
          entry.source_file,
          entry.key + " '" + entry.name + "': attach.archetype '" +
              entry.attach_archetype +
              "' was never declared (missing an 'includes' entry?)."
      );
    }
    result[entry.attach_archetype].push_back(domain::layout::JointAttachment{
        entry.kind,
        LocalJointIndex(target->second, entry.attach_joint),
        entry.name,
        entry.config,
        entry.key
    });
  }
  return result;
}

// LoadArchetypes, without its catch for YAML's own exceptions.
//
// root_file: the root .arow file.
// Returns: every archetype, placed, root first.
// Throws: ArchetypeLoadError for anything it checks; YAML::Exception for a
// value YAML rejects.
// Example: return LoadArchetypesImpl(root_file);
std::vector<Archetype> LoadArchetypesImpl(const std::filesystem::path& root_file
) {
  std::unordered_map<std::string, ParsedArchetype> parsed;
  std::vector<ParsedAttachment> attachments;
  std::unordered_set<std::string> in_progress_files;
  ParseArchetypeFile(root_file, parsed, attachments, in_progress_files);

  auto by_archetype = ByArchetype(parsed, attachments);

  std::vector<std::string> order = DepthFirstOrder(parsed);

  std::unordered_map<std::string, std::size_t> instance_offset;
  std::unordered_map<std::string, std::size_t> placement_index;
  std::size_t running_total = 0;
  for (std::size_t i = 0; i < order.size(); ++i) {
    const ParsedArchetype& archetype = parsed.at(order[i]);
    instance_offset[archetype.name] = running_total;
    placement_index[archetype.name] = i;
    running_total += archetype.copies;
  }

  std::vector<Archetype> result;
  result.reserve(order.size());
  for (const std::string& name : order) {
    const ParsedArchetype& archetype = parsed.at(name);
    std::vector<std::size_t> tree_structure = BuildTreeStructure(archetype);
    std::vector<domain::layout::JointField> fields = BuildFields(archetype);
    bool is_root = !archetype.has_attach;

    std::vector<domain::layout::JointRef> root_parents(
        archetype.copies, domain::layout::JointRef{0, 0}
    );
    if (!is_root) {
      const ParsedArchetype& target = parsed.at(archetype.attach_archetype);
      std::size_t target_joint =
          LocalJointIndex(target, archetype.attach_joint);
      std::size_t target_offset = instance_offset.at(target.name);

      if (target.copies == archetype.copies) {
        for (std::size_t i = 0; i < archetype.copies; ++i) {
          root_parents[i] =
              domain::layout::JointRef{target_offset + i, target_joint};
        }
      } else if (target.copies == 1) {
        for (std::size_t i = 0; i < archetype.copies; ++i) {
          root_parents[i] =
              domain::layout::JointRef{target_offset, target_joint};
        }
      } else {
        Fail(
            archetype.source_file,
            "archetype '" + archetype.name + "' has " +
                std::to_string(archetype.copies) +
                " copies but its attach "
                "target '" +
                target.name + "' has " + std::to_string(target.copies) +
                " -- copies must either match 1:1 or the target must have "
                "exactly one copy shared by every instance."
        );
      }
    }

    std::vector<std::string> joint_names;
    joint_names.reserve(archetype.joints.size());
    for (const ParsedJoint& joint : archetype.joints) {
      joint_names.push_back(joint.name);
    }

    result.emplace_back(
        archetype.name,
        std::move(tree_structure),
        std::move(root_parents),
        is_root,
        std::move(fields),
        std::move(joint_names),
        std::move(by_archetype[archetype.name])
    );
  }
  return result;
}

}  // namespace

std::vector<Archetype> LoadArchetypes(const std::filesystem::path& root_file) {
  // Every explicit check already throws ArchetypeLoadError naming its file.
  // This catches what slips past them, a value YAML::Node::as<T>() rejects
  // (`copies: "four"`), as one too, with less context.
  try {
    return LoadArchetypesImpl(root_file);
  } catch (const ArchetypeLoadError&) {
    throw;
  } catch (const YAML::Exception& e) {
    throw ArchetypeLoadError(
        root_file.string() + ": malformed .arow content: " + e.what()
    );
  }
}

}  // namespace achilles::interface
