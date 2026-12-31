// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for interface/mesh_loader.hpp.

#include "interface/mesh_loader.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <istream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "domain/geometry/mesh_library.hpp"

namespace achilles::interface {

using domain::geometry::TriangleMesh;

namespace {

using Float3 = std::array<float, 3>;

// A material's colors.
// Example: Material red{.diffuse = {1, 0, 0}};
struct Material {
  Float3 diffuse = {1.0F, 1.0F, 1.0F};   // Kd, rgb
  Float3 emission = {0.0F, 0.0F, 0.0F};  // Ke, rgb
};

using Materials = std::unordered_map<std::string, Material>;

// Where a line is, for messages.
// Example: Place place{path.string(), 12};
struct Place {
  std::string file;      // its file
  std::size_t line = 0;  // its number, from 1
};

// Throws for a bad line.
//
// place: the line.
// message: what's wrong.
// Throws: MeshLoadError, always.
// Example: Fail(place, "expected 3 numbers.");
[[noreturn]] void Fail(const Place& place, const std::string& message) {
  throw MeshLoadError(
      place.file + ":" + std::to_string(place.line) + ": " + message
  );
}

// Calls `visit` with each line's keyword and the rest of it, skipping blank
// lines and comments.
//
// path: the file.
// visit: called as visit(place, keyword, rest).
// Throws: MeshLoadError for a file that can't be opened; whatever visit does.
// Example: ForEachLine(path, [&](const Place& at, const auto& key, auto& in) {
// });
template <class Visit>
void ForEachLine(const std::filesystem::path& path, const Visit& visit) {
  std::ifstream file(path);
  if (!file) {
    throw MeshLoadError(path.string() + ": could not be opened.");
  }
  Place place{path.string(), 0};
  std::string line;
  while (std::getline(file, line)) {
    ++place.line;
    std::istringstream in(line);
    std::string keyword;
    if (in >> keyword && keyword.front() != '#') {
      visit(place, keyword, in);
    }
  }
}

// A line's next three numbers.
//
// place: the line.
// in: the line, after its keyword.
// Returns: the numbers.
// Throws: MeshLoadError for fewer, or one that isn't finite.
// Example: positions.push_back(ReadFloat3(place, in));
Float3 ReadFloat3(const Place& place, std::istream& in) {
  Float3 value{};
  for (float& x : value) {
    if (!(in >> x) || !std::isfinite(x)) {
      Fail(place, "expected 3 finite numbers.");
    }
  }
  return value;
}

// A line's file or material name: the rest of it, which may hold spaces.
//
// place: the line.
// in: the line, after its keyword.
// Returns: the name.
// Throws: MeshLoadError when there's none.
// Example: std::string name = ReadName(place, in);
std::string ReadName(const Place& place, std::istream& in) {
  std::string name;
  std::getline(in >> std::ws, name);
  while (!name.empty() && (name.back() == '\r' || name.back() == ' ')) {
    name.pop_back();
  }
  if (name.empty()) {
    Fail(place, "expected a name.");
  }
  return name;
}

// Reads a `.mtl` file's materials.
//
// path: the file.
// materials: (out) every material, added to by name.
// Throws: MeshLoadError for a bad file.
// Example: ReadMaterials(path.parent_path() / name, &materials);
void ReadMaterials(const std::filesystem::path& path, Materials* materials) {
  Material* current = nullptr;
  ForEachLine(
      path,
      [&](const Place& place, const std::string& keyword, std::istream& in) {
        if (keyword == "newmtl") {
          current = &(*materials)[ReadName(place, in)];
          *current = Material{};
        } else if (keyword == "Kd" || keyword == "Ke") {
          if (current == nullptr) {
            Fail(place, keyword + " comes before any newmtl.");
          }
          (keyword == "Kd" ? current->diffuse : current->emission) =
              ReadFloat3(place, in);
        }
      }
  );
}

// One corner of a face, as indices from 0 into the file's lists.
// Example: Corner corner = ParseCorner(place, "4//2", positions, normals);
struct Corner {
  std::size_t position = 0;           // into its positions
  std::optional<std::size_t> normal;  // into its normals, when given
};

// An index as an `.obj` gives it: from 1, or from the end when negative.
//
// place: its line.
// text: the index.
// count: how many there are so far.
// Returns: the index from 0.
// Throws: MeshLoadError for one that isn't a whole number in range.
// Example: std::size_t index = ParseIndex(place, "-1", positions.size());
std::size_t ParseIndex(
    const Place& place, const std::string& text, std::size_t count
) {
  std::istringstream in(text);
  std::int64_t index = 0;
  if (!(in >> index) || !in.eof()) {
    Fail(place, "'" + text + "' is not an index.");
  }
  index = index < 0 ? index + static_cast<std::int64_t>(count) : index - 1;
  if (index < 0 || std::cmp_greater_equal(index, count)) {
    Fail(place, "index '" + text + "' is out of range.");
  }
  return static_cast<std::size_t>(index);
}

// Builds a mesh face by face, sharing the vertices faces have in common.
// Example: MeshBuilder builder; builder.AddFace(place, corners, material);
class MeshBuilder {
 public:
  // Adds a vertex position for faces to name.
  //
  // position: where, m.
  // Example: builder.AddPosition({0, 0, 1});
  void AddPosition(const Float3& position) { positions_.push_back(position); }
  // Adds a normal for faces to name.
  //
  // normal: its direction.
  // Example: builder.AddNormal({0, 0, 1});
  void AddNormal(const Float3& normal) { normals_.push_back(normal); }

  // One corner of a face: `v`, `v/vt`, `v//vn` or `v/vt/vn`.
  //
  // place: its line.
  // text: the corner.
  // Returns: its indices.
  // Throws: MeshLoadError for a bad index.
  // Example: corners.push_back(builder.ParseCorner(place, "4//2"));
  Corner ParseCorner(const Place& place, const std::string& text) const {
    const std::size_t first = text.find('/');
    Corner corner;
    corner.position =
        ParseIndex(place, text.substr(0, first), positions_.size());
    if (first == std::string::npos) {
      return corner;
    }
    const std::size_t second = text.find('/', first + 1);
    if (second != std::string::npos) {
      corner.normal =
          ParseIndex(place, text.substr(second + 1), normals_.size());
    }
    return corner;
  }

  // Adds a face, as a fan of triangles.
  //
  // place: its line.
  // corners: its corners, in order.
  // material: its colors, kept by address: it must outlive the builder.
  // Throws: MeshLoadError for fewer than 3 corners.
  // Example: builder.AddFace(place, corners, &material);
  void AddFace(
      const Place& place,
      const std::vector<Corner>& corners,
      const Material* material
  ) {
    if (corners.size() < 3) {
      Fail(place, "a face needs at least 3 corners.");
    }
    const Float3 flat = FlatNormal(corners);
    std::vector<std::uint32_t> fan;
    fan.reserve(corners.size());
    for (const Corner& corner : corners) {
      fan.push_back(Vertex(
          positions_[corner.position],
          corner.normal ? normals_[*corner.normal] : flat,
          material
      ));
    }
    for (std::size_t i = 2; i < fan.size(); ++i) {
      mesh_.indices.insert(mesh_.indices.end(), {fan[0], fan[i - 1], fan[i]});
    }
  }

  // The mesh so far, leaving the builder empty.
  TriangleMesh Take() { return std::move(mesh_); }

 private:
  // A vertex's index, adding it unless one like it is there.
  //
  // position: where, m.
  // normal: its normal.
  // material: its colors.
  // Returns: its index.
  // Example: std::uint32_t index = Vertex(position, normal, material);
  std::uint32_t Vertex(
      const Float3& position, const Float3& normal, const Material* material
  ) {
    const auto [found, is_new] = vertices_.try_emplace(
        {position, normal, material},
        static_cast<std::uint32_t>(vertices_.size())
    );
    if (is_new) {
      std::vector<float>& vertices = mesh_.vertices;
      vertices.insert(vertices.end(), position.begin(), position.end());
      vertices.insert(vertices.end(), normal.begin(), normal.end());
      std::vector<float>& colors = mesh_.colors;
      const auto& [diffuse, emission] = *material;
      colors.insert(colors.end(), diffuse.begin(), diffuse.end());
      colors.insert(colors.end(), emission.begin(), emission.end());
    }
    return found->second;
  }

  // The unit normal of a face's plane, summed over its edges (Newell's
  // method), so no three corners need be apart.
  //
  // corners: the face's.
  // Returns: the normal, or zero for a face of no area.
  // Example: const Float3 flat = FlatNormal(corners);
  Float3 FlatNormal(const std::vector<Corner>& corners) const {
    Float3 normal{};
    for (std::size_t i = 0; i < corners.size(); ++i) {
      const Float3& a = positions_[corners[i].position];
      const Float3& b = positions_[corners[(i + 1) % corners.size()].position];
      normal[0] += (a[1] - b[1]) * (a[2] + b[2]);
      normal[1] += (a[2] - b[2]) * (a[0] + b[0]);
      normal[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    const float length = std::hypot(normal[0], normal[1], normal[2]);
    if (length > 0.0F) {
      for (float& x : normal) {
        x /= length;
      }
    }
    return normal;
  }

  std::vector<Float3> positions_;  // the file's, in order
  std::vector<Float3> normals_;    // the file's, in order
  // Each distinct vertex's index.
  std::map<std::tuple<Float3, Float3, const Material*>, std::uint32_t>
      vertices_;
  TriangleMesh mesh_;  // so far
};

}  // namespace

TriangleMesh LoadMesh(const std::filesystem::path& path) {
  const Material white;
  Materials materials;
  const Material* material = &white;
  MeshBuilder builder;
  ForEachLine(
      path,
      [&](const Place& place, const std::string& keyword, std::istream& in) {
        if (keyword == "v") {
          builder.AddPosition(ReadFloat3(place, in));
        } else if (keyword == "vn") {
          builder.AddNormal(ReadFloat3(place, in));
        } else if (keyword == "mtllib") {
          ReadMaterials(path.parent_path() / ReadName(place, in), &materials);
        } else if (keyword == "usemtl") {
          const std::string name = ReadName(place, in);
          const auto found = materials.find(name);
          if (found == materials.end()) {
            Fail(place, "no material named '" + name + "'.");
          }
          material = &found->second;
        } else if (keyword == "f") {
          std::vector<Corner> corners;
          for (std::string corner; in >> corner;) {
            corners.push_back(builder.ParseCorner(place, corner));
          }
          builder.AddFace(place, corners, material);
        }
      }
  );
  TriangleMesh mesh = builder.Take();
  if (const std::optional<std::string> why = mesh.WhyInvalid()) {
    throw MeshLoadError(path.string() + ": " + *why);
  }
  return mesh;
}

}  // namespace achilles::interface
