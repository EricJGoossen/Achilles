// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Loads `.arow` files into archetypes.

#pragma once

#include <filesystem>
#include <stdexcept>
#include <vector>

#include "domain/archetype/archetype.hpp"

namespace achilles::interface {

// Thrown for anything wrong with a .arow file or the tree it and its includes
// describe: an unreadable file, bad YAML, an inconsistent field, an unresolved
// attach target, not exactly one root, or an attach cycle. The message names
// the file and archetype.
// Example: catch (const ArchetypeLoadError& e) { std::cerr << e.what(); }
class ArchetypeLoadError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Loads one root .arow file and, recursively, every file it includes (paths
// relative to the including file) into a flat list of Archetypes for
// SimAllocator. Field values are flat arrays keyed by name, matched against an
// Algorithm's Traits<F>::kName only later.
//
// root_file: the root .arow file.
// Returns: every archetype loaded.
// Throws: ArchetypeLoadError unless exactly one archetype has no `attach`
// and it has one copy, every `attach.archetype` names a loaded archetype, the
// attach graph is a tree, and each archetype's joints form one tree.
// Example: auto archetypes = LoadArchetypes("scenes/arm/scene.arow");
std::vector<domain::archetype::Archetype> LoadArchetypes(
    const std::filesystem::path& root_file
);

}  // namespace achilles::interface
