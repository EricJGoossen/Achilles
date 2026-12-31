// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string_view>

#include "display/contract/display.hpp"
#include "display/contract/frame.hpp"
#include "display/views/camera/camera_image.hpp"
#include "display/views/camera/camera_overlay.hpp"
#include "domain/sensing/camera.hpp"
#include "domain/spatial/transform.hpp"
#include "interface/attachment_handle.hpp"

namespace achilles::display {

// What a camera sees: its latest color image over the whole drawing area.
// ShowAxes also draws the world's axes, `axis_length` meters each, over it
// (camera_overlay.hpp). Its depth is its own view (depth_view.hpp).
template <bool ShowAxes>
class BasicCameraView final : public IDisplay {
 public:
  static constexpr std::string_view kName =
      ShowAxes ? "camera with axes" : "camera";
  static constexpr float kWidth = 660.0F;
  static constexpr float kHeight = 540.0F;

  struct Settings {
    // Public on purpose: a display's settings (see display.hpp).
    float axis_length = 2.0F;
  };

  explicit BasicCameraView(
      interface::SensorHandle<domain::sensing::Camera> camera
  )
      : BasicCameraView(camera, Settings{}) {}
  BasicCameraView(
      interface::SensorHandle<domain::sensing::Camera> camera, Settings settings
  )
      : settings(settings), camera_(camera) {}

  Settings settings;

  void Draw(Frame* out) const override {
    const std::optional<CameraImage> latest = CameraImage::Latest(camera_, out);
    if (!latest.has_value()) {
      return;
    }
    const std::size_t pixels =
        std::size_t{latest->frame.width} * latest->frame.height;
    constexpr Rect kWholeArea = {0.0F, 0.0F, 1.0F, 1.0F};
    out->images.push_back(
        {.rgb = std::span(latest->pixels->rgb).first(3 * pixels),
         .width = latest->frame.width,
         .height = latest->frame.height,
         .where = kWholeArea}
    );
    if constexpr (ShowAxes) {
      CameraOverlay(latest->frame, latest->config, kWholeArea, out)
          .Axes(
              domain::spatial::Transform<float>::Identity(),
              settings.axis_length
          );
    }
  }

 private:
  interface::SensorHandle<domain::sensing::Camera> camera_;
};

using CameraView = BasicCameraView<false>;
using CameraAxesView = BasicCameraView<true>;

}  // namespace achilles::display
