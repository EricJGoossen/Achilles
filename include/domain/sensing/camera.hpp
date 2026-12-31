// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A pinhole camera.

#pragma once

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

#include "domain/geometry/mesh_library.hpp"
#include "domain/geometry/unit_meshes.hpp"
#include "domain/geometry/visual_shape.hpp"
#include "domain/math/matrix.hpp"
#include "domain/math/quaternion.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/sensing/sensor.hpp"
#include "domain/setting/setting.hpp"
#include "domain/spatial/transform.hpp"
#include "util/gl/gpu.hpp"

namespace achilles::domain::sensing {

// How many meshes one camera can draw a sample: the fixed capacity that keeps
// its records a fixed size. Every seen body is one, a cylinder two (its
// stripe).
inline constexpr std::size_t kCameraMaxInstances = 1024;

// One image a camera keeps: MaxW x MaxH of room, of which a camera uses its
// own width x height, rows top to bottom, each row left to right.
// Example: const auto& image = handle.State().images[frame.image];
template <std::uint32_t MaxW, std::uint32_t MaxH>
struct CameraImage {
  std::array<std::uint8_t, std::size_t{3} * MaxW * MaxH> rgb{};  // per pixel
  // m along the view axis per pixel, +inf where nothing was hit.
  std::array<float, std::size_t{MaxW} * MaxH> depth{};
};

// What a camera keeps between samples: what it sees this sample, gathered
// body by body (Observe) for Read to draw; two images, so the one a reader
// was handed (latest) stays untouched while the next is written; and when and
// from where the image it's waiting on was rendered.
// Example: const auto& state = sim.Sensor<Camera>("cam").State();
template <std::uint32_t MaxW, std::uint32_t MaxH>
struct CameraState {
  std::array<util::gl::Instance, kCameraMaxInstances> seen{};  // to draw
  std::uint32_t seen_count = 0;   // instances in `seen`
  std::uint32_t seen_bodies = 0;  // bodies seen, for fallback colors
  std::array<CameraImage<MaxW, MaxH>, 2> images{};  // latest, and the other
  std::uint32_t latest = 0;   // which of `images` a reader has
  double pending_time = 0.0;  // when the awaited render was taken, s
  spatial::Transform<float> pending_pose;  // and from where
};

// A camera's reading: which of its state's images is the latest, its size,
// and when and from where it was rendered (one sample before the reading, when
// pipelined). Small on purpose: a reading is copied forward every tick a
// camera doesn't sample, so the pixels stay in the state. width == 0 until
// the first image.
// Example: CameraFrame frame = sim.Sensor<Camera>("cam").Read().value;
struct CameraFrame {
  std::uint32_t image = 0;    // which of the state's images
  std::uint32_t width = 0;    // px; 0 before the first image
  std::uint32_t height = 0;   // px
  double capture_time = 0.0;  // when it was rendered, s since Init
  spatial::Transform<float> world_from_camera;  // from where
};

// A body's world pose: what a camera renders from, at its own body, and places
// every body it sees at.
using CameraPose = quantity::WorldTransform;
// Where a body is drawn, in its frame.
using CameraVisualPose = quantity::VisualPose;
// A body's drawn half-extents.
using CameraVisualExtents = quantity::VisualExtents;
// A body's drawn color.
using CameraVisualColor = quantity::VisualColor;
// A body's drawn shape.
using CameraVisualShape = quantity::VisualShape;

// A pinhole camera: renders every body's visual shape it can see from its
// mount, on the GPU (util/gl/gpu.hpp), into an RGB and a depth image. A
// scanning kind: Observe gathers each body, Read draws them all. MaxW x MaxH
// is the room its records keep, and its size is a setting up to it.
// Pipelined by default: each sample publishes the previous one's render, so
// it never waits on the GPU and arrives one sample late, as from a real camera.
// Example: sim.Sensor<Camera>("rig_camera").Read().value;
template <std::uint32_t MaxW, std::uint32_t MaxH>
class BasicCamera : public Sensor<
                        BasicCamera<MaxW, MaxH>,
                        SimInputs<CameraPose>,
                        CameraState<MaxW, MaxH>,
                        CameraFrame> {
  using Base = Sensor<
      BasicCamera<MaxW, MaxH>,
      SimInputs<CameraPose>,
      CameraState<MaxW, MaxH>,
      CameraFrame>;

 public:
  using Scene = SceneInputs<
      CameraPose,
      CameraVisualPose,
      CameraVisualExtents,
      CameraVisualColor,
      CameraVisualShape>;
  using Pose = CameraPose::Value;
  using Extents = CameraVisualExtents::Value;
  using Color = CameraVisualColor::Value;
  using ShapeCode = CameraVisualShape::Value;
  using Image = CameraImage<MaxW, MaxH>;
  using State = CameraState<MaxW, MaxH>;

  static constexpr std::string_view kListName = "camera";  // its .arow kind

  // How many meshes one body drawn as `shape` takes: a cylinder two, with its
  // stripe; anything else one.
  //
  // shape: the body's visual shape.
  // Returns: its mesh count.
  // Example: total += MeshesFor(shape);
  static constexpr std::size_t MeshesFor(geometry::VisualShape shape) {
    return shape == geometry::VisualShape::kCylinder ? 2 : 1;
  }
  static constexpr std::uint32_t kMaxWidth = MaxW;   // px of room
  static constexpr std::uint32_t kMaxHeight = MaxH;  // px of room

  // Its settings.
  // Example: Camera::Params{.width = 320, .height = 240, .pipelined = false}
  struct Params {
    // Where the camera sits on its body: a pose in the body's frame.
    // Sensor axes: x forward (the view axis), y left, z up -- the image's
    // rows run down -z, its columns along -y.
    spatial::Transform<float> body_from_sensor;
    std::uint32_t width = MaxW;   // px, up to MaxW
    std::uint32_t height = MaxH;  // px, up to MaxH
    // Radians across the image's width; square pixels set the height's.
    float horizontal_fov = std::numbers::pi_v<float> / 2.0F;
    // Pinhole intrinsics, as a calibration gives them (a RealSense's fx, fy,
    // ppx, ppy), in OpenCV's pixel coordinates: (0, 0) is the center of the
    // top-left pixel, not its corner. Left unset, they come from
    // horizontal_fov and the image's center instead.
    float fx = 0.0F;   // px; 0 is unset
    float fy = 0.0F;   // px; 0 is fx, for square pixels
    float cx = -1.0F;  // px, right of pixel 0's center; negative is unset
    float cy = -1.0F;  // px, below pixel 0's center; negative is unset
    // What it sees, in meters along the view axis.
    float near = 0.05F;  // m
    float far = 50.0F;   // m
    // rgb in [0, 1] wherever nothing is hit.
    math::Vector3<float> background{0.08F, 0.09F, 0.11F};
    // Whether a sample publishes the previous render, never waiting on the
    // GPU, rather than waiting for its own.
    bool pipelined = true;
  };

  // Its .arow settings, read by interface::AttachmentSettings.
  static constexpr auto kSettings = std::tuple{
      setting::MountSetting{&Params::body_from_sensor, false},
      setting::Setting{"width", &Params::width},
      setting::Setting{"height", &Params::height},
      setting::Setting{"horizontal_fov", &Params::horizontal_fov},
      setting::Setting{"fx", &Params::fx},
      setting::Setting{"fy", &Params::fy},
      setting::Setting{"cx", &Params::cx},
      setting::Setting{"cy", &Params::cy},
      setting::Setting{"near", &Params::near},
      setting::Setting{"far", &Params::far},
      setting::Setting{"background", &Params::background},
      setting::Setting{"pipelined", &Params::pipelined},
  };

  // What's wrong with `params` -- a size past the camera's capacity, a field of
  // view outside (0, pi), a negative focal length, or clip planes out of order
  // -- or nothing.
  //
  // params: its settings.
  // Returns: what's wrong, or nothing.
  // Example: if (auto why = Camera::WhyInvalid(params)) { throw ...; }
  static std::optional<std::string> WhyInvalid(const Params& params) {
    if (params.width == 0 || params.width > MaxW || params.height == 0 ||
        params.height > MaxH) {
      return "Camera: width and height must be in [1, kMaxWidth] x "
             "[1, kMaxHeight].";
    }
    if (!(params.horizontal_fov > 0.0F &&
          params.horizontal_fov < std::numbers::pi_v<float>)) {
      return "Camera: horizontal_fov must be in (0, pi).";
    }
    if (params.fx < 0.0F || params.fy < 0.0F) {
      return "Camera: fx and fy must not be negative.";
    }
    if (params.near <= 0.0F || params.far <= params.near) {
      return "Camera: needs 0 < near < far.";
    }
    return std::nullopt;
  }

  BasicCamera() = default;
  // A camera from its settings.
  //
  // options: its period.
  // params: its mount, image and lens.
  // Requires: WhyInvalid(params) is empty.
  // Example: Camera camera(AttachmentOptions{.period = 1.0F / 30.0F}, params);
  BasicCamera(AttachmentOptions options, const Params& params)
      : Base(options), params_(params) {
    assert(!WhyInvalid(params_) && "Camera: invalid params.");
  }

  // Its settings, as configured.
  const Params& GetParams() const { return params_; }

  // The pinhole it renders with, in pixels: what a calibration of it would
  // report, (0, 0) the center of the top-left pixel. The pixel (col, row) sees
  // along (1, (cx - col) / fx, (cy - row) / fy) in the camera's own axes.
  // Example: float focal = camera.GetIntrinsics().fx;
  struct Intrinsics {
    float fx = 0.0F;  // focal length across, px
    float fy = 0.0F;  // focal length down, px
    float cx = 0.0F;  // principal point, px right of pixel 0's center
    float cy = 0.0F;  // principal point, px below pixel 0's center
  };
  // Its pinhole, whether set in pixels or by its field of view.
  //
  // Returns: the intrinsics, in px.
  // Example: Camera::Intrinsics k = camera.GetIntrinsics();
  Intrinsics GetIntrinsics() const {
    const float half_width = 0.5F * static_cast<float>(params_.width);
    const float half_height = 0.5F * static_cast<float>(params_.height);
    return {
        half_width * FocalX(),
        half_height * FocalY(),
        (half_width * (1.0F + CenterX())) - 0.5F,
        (half_height * (1.0F + CenterY())) - 0.5F
    };
  }

  // Where a point lands in its image, by the lens's one forward model:
  // distortion belongs here too, once modelled.
  //
  // point: in the camera's own axes, in front of it (x > 0).
  // Returns: fractions of the image's width and height from its top-left
  //   corner, outside [0, 1] when out of frame.
  // Example: auto [u, v] = camera.ImagePoint(point_in_sensor);
  std::array<float, 2> ImagePoint(const math::Vector3<float>& point) const {
    return {
        0.5F * (1.0F + CenterX() - (FocalX() * point.Y() / point.X())),
        0.5F * (1.0F + CenterY() - (FocalY() * point.Z() / point.X()))
    };
  }

  // One body of a sample: unless its extents are zero, adds its shape to what
  // this sample sees -- at its world pose composed with its visual pose,
  // shifted out along that frame's +y by its half-height (limbs hang off their
  // joint), colored by its color or a fallback -- and a cylinder's stripe too.
  // A mesh isn't shifted, and its own colors stand unless tinted.
  //
  // pose: its own body's pose, unused: Read renders from it.
  // body_pose: the seen body's pose in world.
  // visual_pose: where it's drawn, in its frame.
  // extents: its drawn half-extents, or a mesh's scale.
  // color: its rgb, or zero for a fallback, or a mesh's own.
  // shape: its visual_shape code.
  // state: (out) what this sample sees.
  // Example: camera.Observe(tick, own, body, visual, extents, rgb, shape, &s);
  void Observe(
      const AttachmentTick& /*tick*/,
      const Pose& /*pose*/,
      const Pose& body_pose,
      const Pose& visual_pose,
      const Extents& extents,
      const Color& color,
      const ShapeCode& shape,
      State* state
  ) const {
    if (extents.IsZero()) {
      return;
    }
    const spatial::Transform<float> world_from_visual =
        body_pose * geometry::ToVisualPose(visual_pose);
    const geometry::VisualShape drawn = geometry::ShapeOf(shape.Value());
    if (drawn == geometry::VisualShape::kMesh) {
      const math::Vector3<float> tint =
          color.IsZero() ? math::Vector3<float>(1.0F, 1.0F, 1.0F) : color;
      const std::uint32_t mesh =
          kLibraryMeshes + geometry::MeshIndexOf(shape.Value());
      See(world_from_visual, extents, tint, mesh, state);
      return;
    }
    const spatial::Transform<float> world_from_shape =
        world_from_visual * spatial::Transform<float>(
                                math::Vector3<float>(0.0F, extents.Y(), 0.0F),
                                math::Quaternion<float>::Identity()
                            );
    const math::Vector3<float> rgb =
        color.IsZero() ? FallbackColor(state->seen_bodies) : color;
    ++state->seen_bodies;
    switch (drawn) {
      case geometry::VisualShape::kSphere:
        See(world_from_shape, extents, rgb, kSphereMesh, state);
        break;
      case geometry::VisualShape::kCylinder:
        See(world_from_shape, extents, rgb, kCylinderMesh, state);
        See(world_from_shape, extents, StripeColor(rgb), kStripeMesh, state);
        break;
      case geometry::VisualShape::kBox:
        See(world_from_shape, extents, rgb, kBoxMesh, state);
        break;
      case geometry::VisualShape::kMesh:
        break;  // drawn above
    }
  }

  // Renders what this sample saw from the camera, then publishes an image:
  // this tick's, or -- pipelined -- the previous sample's.
  //
  // tick: this tick, keying the render's buffers.
  // pose: its own body's pose in world.
  // state: (out) the images, and what's pending.
  // out: (out) which image is latest, its size and when it was taken.
  // Example: camera.Read(tick, pose, &state, &frame);
  void Read(
      const AttachmentTick& tick,
      const Pose& pose,
      State* state,
      CameraFrame* out
  ) const {
    const spatial::Transform<float> world_from_camera =
        pose * params_.body_from_sensor;
    util::gl::Render(
        tick.stream,
        MakeView(world_from_camera),
        Meshes(),
        std::span(state->seen).first(state->seen_count)
    );
    state->seen_count = 0;
    state->seen_bodies = 0;
    const std::uint32_t next = 1U - state->latest;
    Image& image = state->images[next];
    const std::size_t pixels = std::size_t{params_.width} * params_.height;
    const bool ready = util::gl::Readback(
        tick.stream,
        params_.pipelined,
        std::span(image.rgb).first(3 * pixels),
        std::span(image.depth).first(pixels)
    );
    const double rendered_at =
        params_.pipelined ? state->pending_time : tick.time;
    const spatial::Transform<float> rendered_from =
        params_.pipelined ? state->pending_pose : world_from_camera;
    state->pending_time = tick.time;
    state->pending_pose = world_from_camera;
    if (!ready) {
      *out = CameraFrame{};
      return;
    }
    state->latest = next;
    *out = {next, params_.width, params_.height, rendered_at, rendered_from};
  }

 private:
  // Meshes()' order: a box, then a sphere, a cylinder and its stripe, then
  // every MeshLibrary mesh.
  static constexpr std::uint32_t kBoxMesh = 0;
  static constexpr std::uint32_t kSphereMesh = 1;     // UnitSphere
  static constexpr std::uint32_t kCylinderMesh = 2;   // UnitCylinder
  static constexpr std::uint32_t kStripeMesh = 3;     // UnitCylinderStripe
  static constexpr std::uint32_t kLibraryMeshes = 4;  // MeshLibrary's first

  // The meshes a camera can draw, as the GPU takes them.
  // Example: thread_local MeshTable table;
  struct MeshTable {
    std::array<
        util::gl::MeshData,
        kLibraryMeshes + geometry::MeshLibrary::kCapacity>
        meshes{};           // the unit shapes, then the library's
    std::size_t count = 0;  // of them filled
  };

  // Every mesh to draw with: the unit shapes and the MeshLibrary's. Each
  // thread keeps its own table and adds only what's new since, so a render
  // allocates nothing.
  //
  // Returns: in kBoxMesh .. kStripeMesh order, then the library's.
  // Example: util::gl::Render(stream, view, Meshes(), instances);
  static std::span<const util::gl::MeshData> Meshes() {
    thread_local MeshTable table;
    if (table.count == 0) {
      table.meshes[kBoxMesh] = ToMeshData(geometry::UnitCube());
      table.meshes[kSphereMesh] = ToMeshData(geometry::UnitSphere());
      table.meshes[kCylinderMesh] = ToMeshData(geometry::UnitCylinder());
      table.meshes[kStripeMesh] = ToMeshData(geometry::UnitCylinderStripe());
      table.count = kLibraryMeshes;
    }
    const geometry::MeshLibrary& library = geometry::MeshLibrary::Get();
    const std::size_t total = kLibraryMeshes + library.Size();
    for (; table.count < total; ++table.count) {
      const geometry::TriangleMesh& mesh =
          library.At(table.count - kLibraryMeshes);
      table.meshes[table.count] = {mesh.vertices, mesh.indices, mesh.colors};
    }
    return std::span(table.meshes).first(table.count);
  }
  // A unit mesh, as the GPU takes it.
  //
  // mesh: the unit mesh.
  // Returns: its vertices and indices.
  // Example: ToMeshData(geometry::UnitCube());
  static util::gl::MeshData ToMeshData(const geometry::UnitMesh& mesh) {
    return {mesh.vertices, mesh.indices};
  }

  // Adds one instance of a mesh to what this sample sees: `world_from_shape`
  // scaled by `extents` along its own axes (the unit mesh spans [-1, 1]^3).
  //
  // world_from_shape: where it's drawn.
  // extents: its half-extents.
  // rgb: its color.
  // mesh: which of Meshes().
  // state: (out) what this sample sees.
  // Requires: room for one more instance; Simulation::Init checks the scene.
  // Example: See(world_from_shape, extents, rgb, kBoxMesh, state);
  static void See(
      const spatial::Transform<float>& world_from_shape,
      const Extents& extents,
      const math::Vector3<float>& rgb,
      std::uint32_t mesh,
      State* state
  ) {
    assert(
        state->seen_count < kCameraMaxInstances &&
        "Camera: sees more than kCameraMaxInstances meshes; Simulation::Init "
        "checks the scene has no more."
    );
    util::gl::Instance& instance = state->seen[state->seen_count++];
    const math::Matrix<float, 3, 3> rotation =
        world_from_shape.Rotation().ToRotationMatrix();
    const math::Vector3<float>& t = world_from_shape.Translation();
    const std::array<float, 3> scale = {extents.X(), extents.Y(), extents.Z()};
    for (std::size_t col = 0; col < 3; ++col) {
      for (std::size_t row = 0; row < 3; ++row) {
        instance.model[(col * 4) + row] = rotation(row, col) * scale[col];
      }
      instance.model[(col * 4) + 3] = 0.0F;
    }
    instance.model[12] = t.X();
    instance.model[13] = t.Y();
    instance.model[14] = t.Z();
    instance.model[15] = 1.0F;
    instance.rgb = {rgb.X(), rgb.Y(), rgb.Z()};
    instance.mesh = mesh;
  }

  // A deterministic, spread-out color for the index-th body seen that gives
  // none of its own: golden-ratio hue stepping keeps consecutive bodies
  // distinct with no random state.
  //
  // index: which body seen this sample.
  // Returns: an rgb in [0, 1].
  // Example: rgb = FallbackColor(state->seen_bodies);
  static math::Vector3<float> FallbackColor(std::uint32_t index) {
    constexpr float kGoldenRatioConjugate = 0.6180339887F;
    const float hue =
        std::fmod(static_cast<float>(index) * kGoldenRatioConjugate, 1.0F);
    const float h6 = hue * 6.0F;
    const auto sector = static_cast<int>(h6);
    const float f = h6 - static_cast<float>(sector);
    constexpr float kValue = 0.9F;
    constexpr float kSaturation = 0.55F;
    const float p = kValue * (1.0F - kSaturation);
    const float q = kValue * (1.0F - (kSaturation * f));
    const float t = kValue * (1.0F - (kSaturation * (1.0F - f)));
    switch (sector % 6) {
      case 0:
        return {kValue, t, p};
      case 1:
        return {q, kValue, p};
      case 2:
        return {p, kValue, t};
      case 3:
        return {p, q, kValue};
      case 4:
        return {t, p, kValue};
      default:
        return {kValue, p, q};
    }
  }

  // The color a cylinder's stripe is drawn in: a darker shade of the body's,
  // or, for a body already too dark for darker to show (a black tire), a
  // lighter one.
  //
  // rgb: the body's color.
  // Returns: the stripe's.
  // Example: See(world_from_shape, extents, StripeColor(rgb), mesh, state);
  static math::Vector3<float> StripeColor(const math::Vector3<float>& rgb) {
    const float luminance =
        (0.2126F * rgb.X()) + (0.7152F * rgb.Y()) + (0.0722F * rgb.Z());
    if (luminance < 0.3F) {
      constexpr float kLighten = 0.55F;
      return {
          rgb.X() + ((1.0F - rgb.X()) * kLighten),
          rgb.Y() + ((1.0F - rgb.Y()) * kLighten),
          rgb.Z() + ((1.0F - rgb.Z()) * kLighten)
      };
    }
    constexpr float kDarken = 0.4F;
    return {rgb.X() * kDarken, rgb.Y() * kDarken, rgb.Z() * kDarken};
  }

  // GL's eye axes in the sensor's: right is -y, up is +z, and the eye looks
  // down its own -z, which is the sensor's +x.
  static constexpr std::array<std::array<float, 3>, 3> kEyeFromSensor = {{
      {0.0F, -1.0F, 0.0F},
      {0.0F, 0.0F, 1.0F},
      {-1.0F, 0.0F, 0.0F},
  }};

  // The pinhole's focal length, in half image widths.
  float FocalX() const {
    if (params_.fx > 0.0F) {
      return 2.0F * params_.fx / static_cast<float>(params_.width);
    }
    return 1.0F / std::tan(0.5F * params_.horizontal_fov);
  }
  // The pinhole's focal length, in half image heights.
  float FocalY() const {
    const float fy = params_.fy > 0.0F ? params_.fy : params_.fx;
    if (fy > 0.0F) {
      return 2.0F * fy / static_cast<float>(params_.height);
    }
    return FocalX() * static_cast<float>(params_.width) /
           static_cast<float>(params_.height);
  }

  // The principal point's offset right of the image's center, in half image
  // widths. cx counts from the first pixel's center, half a pixel in from the
  // image's edge.
  float CenterX() const {
    return params_.cx < 0.0F
               ? 0.0F
               : (2.0F * (params_.cx + 0.5F) / static_cast<float>(params_.width)
                 ) - 1.0F;
  }
  // The principal point's offset below the image's center, in half image
  // heights.
  float CenterY() const {
    return params_.cy < 0.0F ? 0.0F
                             : (2.0F * (params_.cy + 0.5F) /
                                static_cast<float>(params_.height)) -
                                   1.0F;
  }

  // The view (world to GL eye) and perspective projection, column-major.
  //
  // world_from_camera: the camera's pose in world.
  // Returns: the GPU's view of this render.
  // Example: util::gl::Render(stream, MakeView(world_from_camera), ...);
  util::gl::CameraView MakeView(
      const spatial::Transform<float>& world_from_camera
  ) const {
    const spatial::Transform<float> sensor_from_world =
        world_from_camera.Inverse();
    const math::Matrix<float, 3, 3> rotation =
        sensor_from_world.Rotation().ToRotationMatrix();
    const math::Vector3<float>& t = sensor_from_world.Translation();
    const std::array<float, 3> translation = {t.X(), t.Y(), t.Z()};

    util::gl::CameraView view;
    for (std::size_t row = 0; row < 3; ++row) {
      float offset = 0.0F;
      for (std::size_t k = 0; k < 3; ++k) {
        offset += kEyeFromSensor[row][k] * translation[k];
      }
      for (std::size_t col = 0; col < 3; ++col) {
        float sum = 0.0F;
        for (std::size_t k = 0; k < 3; ++k) {
          sum += kEyeFromSensor[row][k] * rotation(k, col);
        }
        view.view[(col * 4) + row] = sum;
      }
      view.view[12 + row] = offset;
    }
    view.view[15] = 1.0F;

    const float n = params_.near;
    const float f = params_.far;
    view.projection[0] = FocalX();
    view.projection[5] = FocalY();
    // An off-center principal point shears the frustum; NDC y grows up, and
    // the eye looks down -z.
    view.projection[8] = -CenterX();
    view.projection[9] = CenterY();
    view.projection[10] = (f + n) / (n - f);
    view.projection[11] = -1.0F;
    view.projection[14] = 2.0F * f * n / (n - f);

    view.width = params_.width;
    view.height = params_.height;
    view.background = {
        params_.background.X(), params_.background.Y(), params_.background.Z()
    };
    return view;
  }

  Params params_;  // its settings
};

// The camera kind the sim hosts: room for images up to 1280 x 800, each camera
// sized by its own width and height within that. Every camera's records take
// that room (~14 MB) whatever it uses; a scene with no camera costs nothing.
using Camera = BasicCamera<1280, 800>;

}  // namespace achilles::domain::sensing
