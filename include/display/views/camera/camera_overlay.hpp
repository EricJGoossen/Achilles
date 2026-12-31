// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <optional>

#include "display/contract/frame.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/camera.hpp"
#include "domain/spatial/transform.hpp"

namespace achilles::display {

// Draws things placed in the world over a camera's image, through the camera's
// own lens from the pose the image was taken at, so they sit on what the image
// shows. An overlay: in the frame, never in the camera's image, and always in
// front of the scene. For any display that shows a camera, Achilles's own or a
// caller's.
//
// Example:
//   const CameraOverlay overlay(latest->frame, latest->config, area, out);
//   overlay.Axes(world_from_plate, 0.2F);
class CameraOverlay {
 public:
  using Vector3 = domain::math::Vector3<float>;
  using Transform = domain::spatial::Transform<float>;

  // frame: the camera's reading whose image is shown (CameraImage::frame).
  // camera: its configuration (CameraImage::config), copied.
  // area: where in the drawing area the image is.
  // out: (out) the frame drawn into; must outlive this.
  // Requires: `out` isn't null.
  CameraOverlay(
      const domain::sensing::CameraFrame& frame,
      const domain::sensing::Camera& camera,
      const Rect& area,
      Frame* out
  )
      : camera_from_world_(frame.world_from_camera.Inverse()),
        camera_(camera),
        area_(area),
        out_(out) {
    assert(out != nullptr && "CameraOverlay needs a frame to draw into");
  }

  // Draws the part of the world segment `from`-`to` that's in view.
  //
  // from, to: its ends, in world.
  // color: its color.
  // Returns: whether any of it is in view.
  // Example: overlay.Line(muzzle, target, {1.0F, 1.0F, 0.0F});
  bool Line(const Vector3& from, const Vector3& to, const Color& color) const {
    Vector3 a = InCamera(from);
    Vector3 b = InCamera(to);
    // In front of the lens only: a point at or behind it has no image.
    const float near = camera_.GetParams().near;
    if (a.X() < near && b.X() < near) {
      return false;
    }
    if (a.X() < near) {
      a = a + ((b - a) * ((near - a.X()) / (b.X() - a.X())));
    } else if (b.X() < near) {
      b = a + ((b - a) * ((near - a.X()) / (b.X() - a.X())));
    }
    const std::optional<std::array<float, 4>> segment =
        ClipToImage(camera_.ImagePoint(a), camera_.ImagePoint(b));
    if (!segment.has_value()) {
      return false;
    }
    const std::array<float, 4>& s = *segment;
    out_->lines.push_back(
        {.color = color,
         .xy =
             {area_.x + (s[0] * area_.width),
              area_.y + (s[1] * area_.height),
              area_.x + (s[2] * area_.width),
              area_.y + (s[3] * area_.height)}}
    );
    return true;
  }

  // Draws a coordinate frame's axes from its origin: x red, y green, z blue.
  //
  // world_from_frame: the coordinate frame's pose.
  // length: each axis's, in meters.
  // Example: overlay.Axes(Transform::Identity(), 2.0F);  // the world's own
  void Axes(const Transform& world_from_frame, float length) const {
    const Vector3& origin = world_from_frame.Translation();
    const auto axis = [&](const Vector3& along, const Color& color) {
      Line(origin, origin + world_from_frame.Rotation().Rotate(along), color);
    };
    axis(Vector3(length, 0.0F, 0.0F), {0.85F, 0.25F, 0.25F});
    axis(Vector3(0.0F, length, 0.0F), {0.25F, 0.85F, 0.25F});
    axis(Vector3(0.0F, 0.0F, length), {0.25F, 0.45F, 0.95F});
  }

  // The part of the image-space segment p0-p1 inside [0, 1] x [0, 1]
  // (Liang-Barsky).
  //
  // p0, p1: its ends, as fractions of the image's width and height.
  // Returns: x0, y0, x1, y1 of what's inside, or nothing.
  // Example: ClipToImage({0.5F, 0.5F}, {1.5F, 0.5F});  // {0.5, 0.5, 1, 0.5}
  static std::optional<std::array<float, 4>> ClipToImage(
      const std::array<float, 2>& p0, const std::array<float, 2>& p1
  ) {
    const std::array<float, 2> d = {p1[0] - p0[0], p1[1] - p0[1]};
    float enter = 0.0F;
    float leave = 1.0F;
    for (std::size_t axis = 0; axis < 2; ++axis) {
      if (d[axis] == 0.0F) {
        if (p0[axis] < 0.0F || p0[axis] > 1.0F) {
          return std::nullopt;
        }
        continue;
      }
      const float t0 = (0.0F - p0[axis]) / d[axis];
      const float t1 = (1.0F - p0[axis]) / d[axis];
      enter = std::max(enter, std::min(t0, t1));
      leave = std::min(leave, std::max(t0, t1));
    }
    if (enter > leave) {
      return std::nullopt;
    }
    return std::array<float, 4>{
        p0[0] + (enter * d[0]),
        p0[1] + (enter * d[1]),
        p0[0] + (leave * d[0]),
        p0[1] + (leave * d[1])
    };
  }

 private:
  // A world point in the camera's axes: x forward, y left, z up.
  // Example: InCamera(point).X();  // its distance along the view axis
  Vector3 InCamera(const Vector3& point) const {
    return camera_from_world_.Rotation().Rotate(point) +
           camera_from_world_.Translation();
  }

  Transform camera_from_world_;     // when the image was taken
  domain::sensing::Camera camera_;  // the lens
  Rect area_;                       // where the image is drawn
  Frame* out_;                      // drawn into
};

}  // namespace achilles::display
