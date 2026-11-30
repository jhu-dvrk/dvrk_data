// SPDX-License-Identifier: MIT
#include <gst/gst.h>
#include <rclcpp/rclcpp.hpp>
#include <glib-unix.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <dvrk_data/config.hpp>
#include <dvrk_data/color_adjustment.hpp>
#include <dvrk_data/cpu_timestamp_meta.hpp>
#include <dvrk_data/latest_video.hpp>
#include <dvrk_data/dvrk_gst_socket.hpp>
#include <dvrk_data/stereo_common.hpp>
#include <dvrk_data/video_caps.hpp>

namespace {

struct CommandLineOptions {
  std::string config_file;
  std::string input;
  std::string color_file;
};

struct CropValues {
  int left = 0;
  int right = 0;
  int top = 0;
  int bottom = 0;
};

void print_usage(const char *executable) {
  std::cerr << "Usage: " << executable << " -c <config.json> [-i|--input <stereo>] [--color-adjustment <file.json>]" << std::endl;
}

bool parse_arguments(int argc, char *argv[], CommandLineOptions &options) {
  bool seen_config = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") {
      break;
    }

    if ((arg == "-c" || arg == "--config") && i + 1 < argc) {
      if (seen_config) {
        std::cerr << "Error: multiple -c arguments are not supported."
                  << std::endl;
        return false;
      }
      options.config_file = argv[++i];
      seen_config = true;
      continue;
    }

    if ((arg == "-i" || arg == "--input") && i + 1 < argc && options.input.empty()) {
      options.input = argv[++i];
      continue;
    }
    if (arg == "--color-adjustment" && i + 1 < argc && options.color_file.empty()) {
      options.color_file = argv[++i];
      continue;
    }
    if (arg == "-h" || arg == "--help") { print_usage(argv[0]); std::exit(0); }
    std::cerr << "Error: unknown argument '" << arg << "'." << std::endl;
    return false;
  }

  if (!seen_config) {
    std::cerr << "Error: exactly one config file is required." << std::endl;
    return false;
  }

  return true;
}

int clip_int(const int value, const int min_value, const int max_value) {
  return std::max(min_value, std::min(max_value, value));
}

std::pair<int, int> offset_valid_range(const int working_size,
                                       const int eye_size) {
  const int crop_total = std::max(0, working_size - eye_size);
  const int center = crop_total / 2;

  const int min_half = -center;
  const int max_half = crop_total - center;

  const int min_offset =
      static_cast<int>(std::ceil(2.0 * static_cast<double>(min_half))) + 1;
  const int max_offset =
      static_cast<int>(std::floor(2.0 * static_cast<double>(max_half))) - 1;

  if (min_offset > max_offset) {
    return {0, 0};
  }
  return {min_offset, max_offset};
}

int clamp_offset_to_valid(const int working_size, const int eye_size,
                           const int offset_px) {
  const auto [min_offset, max_offset] =
      offset_valid_range(working_size, eye_size);
  return clip_int(offset_px, min_offset, max_offset);
}

int normalize_eye_size_for_even_crop(const int working_size,
                                     const int requested_eye_size) {
  if (working_size <= 0) {
    return std::max(1, requested_eye_size);
  }

  int eye_size = clip_int(requested_eye_size, 1, working_size);
  if (((working_size - eye_size) & 1) != 0) {
    if (eye_size > 1) {
      --eye_size;
    } else if (eye_size < working_size) {
      ++eye_size;
    }
  }
  return eye_size;
}

std::pair<int, int> compute_axis_starts(const int crop_total,
                                        const int offset_px) {
  const int center = crop_total / 2;
  const int negative_start =
      center -
      static_cast<int>(std::floor(static_cast<double>(offset_px) / 2.0));
  const int positive_start =
      center +
      static_cast<int>(std::ceil(static_cast<double>(offset_px) / 2.0));
  return {negative_start, positive_start};
}

CropValues compute_eye_crop(const int working_w, const int working_h,
                             const int eye_w, const int eye_h,
                             const int baseline_px,
                             const int vertical_offset_px, const int sign) {
  const int crop_x_total = std::max(0, working_w - eye_w);
  const int crop_y_total = std::max(0, working_h - eye_h);

  const auto [left_start, right_start] =
      compute_axis_starts(crop_x_total, baseline_px);
  const auto [top_start, bottom_start] =
      compute_axis_starts(crop_y_total, vertical_offset_px);

  CropValues crop;
  crop.left = (sign < 0 ? left_start : right_start) & ~1;
  crop.right = (crop_x_total - crop.left) & ~1;
  crop.top = (sign < 0 ? top_start : bottom_start) & ~1;
  crop.bottom = (crop_y_total - crop.top) & ~1;
  return crop;
}

struct EyeInputState {
  bool left;
  gint64 last_source_ts = 0;
};

GstPadProbeReturn input_timestamp_probe_cb(GstPad *, GstPadProbeInfo *info,
                                          gpointer user_data) {
  auto &state = *static_cast<EyeInputState *>(user_data);
  if (info->type & GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM) {
    if (GST_EVENT_TYPE(GST_PAD_PROBE_INFO_EVENT(info)) == GST_EVENT_STREAM_START)
      state.last_source_ts = 0;
    return GST_PAD_PROBE_OK;
  }
  if (!(info->type & GST_PAD_PROBE_TYPE_BUFFER)) return GST_PAD_PROBE_OK;
  GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
  auto timestamps = dc_buffer_get_frame_timestamps(buffer);
  auto &source_ts = state.left ? timestamps.left_source_ts : timestamps.right_source_ts;
  // The source emits when either eye changes. Avoid reprocessing this eye when
  // only its peer changed; this is deduplication, never timestamp matching.
  if (source_ts > 0 && source_ts == state.last_source_ts) return GST_PAD_PROBE_DROP;
  if (source_ts == 0) source_ts = dc_clock_realtime_ns();
  state.last_source_ts = source_ts;
  auto &references = state.left ? timestamps.left_reference_timestamps : timestamps.right_reference_timestamps;
  if (references.empty()) references = dc_buffer_get_reference_timestamps(buffer);
  buffer = gst_buffer_make_writable(buffer);
  GST_PAD_PROBE_INFO_DATA(info) = buffer;
  dc_buffer_set_frame_timestamps(buffer, timestamps);
  return GST_PAD_PROBE_OK;
}

void add_probe(GstElement *pipeline, const std::string &element_name,
               GstPadProbeCallback callback, gpointer user_data) {
  GstElement *element =
      gst_bin_get_by_name(GST_BIN(pipeline), element_name.c_str());
  if (element == nullptr) {
    return;
  }

  GstPad *pad = gst_element_get_static_pad(element, "src");
  if (pad != nullptr) {
    gst_pad_add_probe(pad, static_cast<GstPadProbeType>(GST_PAD_PROBE_TYPE_BUFFER | GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM),
                      callback, user_data, nullptr);
    gst_object_unref(pad);
  }
  gst_object_unref(element);
}

std::string build_pipeline_string(const dvrk_data::AppConfig &cfg) {
  int base_crop_w = cfg.crop_width > 0 ? cfg.crop_width : cfg.original_width;
  int base_crop_h = cfg.crop_height > 0 ? cfg.crop_height : cfg.original_height;
  base_crop_w = normalize_eye_size_for_even_crop(cfg.original_width, base_crop_w);
  base_crop_h =
      normalize_eye_size_for_even_crop(cfg.original_height, base_crop_h);

  int aspect_crop_l = 0;
  int aspect_crop_r = 0;
  int aspect_crop_t = 0;
  int aspect_crop_b = 0;

  if (cfg.preserve_size && cfg.original_width > 0 && cfg.original_height > 0) {
    const double orig_aspect = static_cast<double>(cfg.original_width) /
                               static_cast<double>(cfg.original_height);
    int w_c_prime = std::min(
        base_crop_w, static_cast<int>(std::round(base_crop_h * orig_aspect)));
    int h_c_prime = std::min(
        base_crop_h, static_cast<int>(std::round(base_crop_w / orig_aspect)));

    int diff_x = base_crop_w - w_c_prime;
    int diff_y = base_crop_h - h_c_prime;
    diff_x = (diff_x + 1) & ~1;
    diff_y = (diff_y + 1) & ~1;

    aspect_crop_l = diff_x / 2;
    aspect_crop_r = diff_x - aspect_crop_l;
    aspect_crop_t = diff_y / 2;
    aspect_crop_b = diff_y - aspect_crop_t;
  }

  const int eye_w = cfg.preserve_size ? cfg.original_width : base_crop_w;
  const int eye_h = cfg.preserve_size ? cfg.original_height : base_crop_h;

  const int horizontal_shift_px = clamp_offset_to_valid(
      cfg.original_width, base_crop_w, cfg.horizontal_shift_px);
  const int vertical_shift_px = clamp_offset_to_valid(
      cfg.original_height, base_crop_h, cfg.vertical_shift_px);

  CropValues left_crop =
      compute_eye_crop(cfg.original_width, cfg.original_height, base_crop_w,
                       base_crop_h, horizontal_shift_px, vertical_shift_px, -1);
  CropValues right_crop =
      compute_eye_crop(cfg.original_width, cfg.original_height, base_crop_w,
                       base_crop_h, horizontal_shift_px, vertical_shift_px, 1);

  if (cfg.preserve_size) {
    left_crop.left += aspect_crop_l;
    left_crop.right += aspect_crop_r;
    left_crop.top += aspect_crop_t;
    left_crop.bottom += aspect_crop_b;

    right_crop.left += aspect_crop_l;
    right_crop.right += aspect_crop_r;
    right_crop.top += aspect_crop_t;
    right_crop.bottom += aspect_crop_b;
  }

  std::string scale_suffix;
  if (cfg.preserve_size && cfg.original_width > 0 && cfg.original_height > 0) {
    scale_suffix = " ! videoscale ! video/x-raw,width=" +
                   std::to_string(cfg.original_width) +
                   ",height=" + std::to_string(cfg.original_height);
  }

  const std::string input_chain = cfg.stereo.gst_input +
      " ! queue name=__raw_stereo_q__ max-size-buffers=1 leaky=downstream ! tee name=__raw_stereo__ ";
  const std::string left_input = "__raw_stereo__. ! queue max-size-buffers=1 leaky=downstream"
      " ! videocrop left=0 right=" + std::to_string(cfg.original_width) +
      " ! video/x-raw,width=" + std::to_string(cfg.original_width);
  const std::string right_input = "__raw_stereo__. ! queue max-size-buffers=1 leaky=downstream"
      " ! videocrop left=" + std::to_string(cfg.original_width) + " right=0"
      " ! video/x-raw,width=" + std::to_string(cfg.original_width);
  const std::string left_chain =
      left_input +
      " ! queue name=__left_src_q__ max-size-buffers=1 max-size-time=0 "
      "max-size-bytes=0 leaky=downstream"
      " ! videobalance name=left_balance brightness=" + std::to_string(cfg.left_color.brightness) +
      " contrast=" + std::to_string(cfg.left_color.contrast) +
      " saturation=" + std::to_string(cfg.left_color.saturation) +
      " hue=" + std::to_string(cfg.left_color.hue) +
      " ! videocrop name=left_crop left=" + std::to_string(left_crop.left) +
      " right=" + std::to_string(left_crop.right) +
      " top=" + std::to_string(left_crop.top) +
      " bottom=" + std::to_string(left_crop.bottom) + scale_suffix +
      " ! videoconvert ! video/x-raw,format=I420,width=" +
      std::to_string(eye_w) + ",height=" + std::to_string(eye_h) +
      " ! " + dvrk_video::LatestVideoMixers::sink("__latest_left__");

  const std::string right_chain =
      right_input +
      " ! queue name=__right_src_q__ max-size-buffers=1 max-size-time=0 "
      "max-size-bytes=0 leaky=downstream"
      " ! videobalance name=right_balance brightness=" + std::to_string(cfg.right_color.brightness) +
      " contrast=" + std::to_string(cfg.right_color.contrast) +
      " saturation=" + std::to_string(cfg.right_color.saturation) +
      " hue=" + std::to_string(cfg.right_color.hue) +
      " ! videocrop name=right_crop left=" + std::to_string(right_crop.left) +
      " right=" + std::to_string(right_crop.right) +
      " top=" + std::to_string(right_crop.top) +
      " bottom=" + std::to_string(right_crop.bottom) + scale_suffix +
      " ! videoconvert ! video/x-raw,format=I420,width=" +
      std::to_string(eye_w) + ",height=" + std::to_string(eye_h) +
      " ! " + dvrk_video::LatestVideoMixers::sink("__latest_right__");

  std::string output_chain =
      dvrk_video::LatestVideoMixers::source("__stereo_mix__") +
      " ! video/x-raw,format=I420,width=" + std::to_string(2 * eye_w) +
      ",height=" + std::to_string(eye_h);

  std::string outputs;
  if (cfg.stereo.gst_output.empty()) {
    outputs = " ! fakesink sync=false";
  } else {
    const std::string abstract_name = dvrk_gst::resolve(cfg.stereo.gst_output);
    outputs =
        " ! queue name=__stereo_output_q__ max-size-buffers=1 max-size-time=0 "
        "max-size-bytes=0 leaky=downstream ! " +
        dvrk_gst::build_sink(abstract_name);
  }

  return input_chain + left_chain + " " + right_chain + " " + output_chain + " " + outputs;
}

}  // namespace

int main(int argc, char *argv[]) {
  gst_init(&argc, &argv);
  rclcpp::init(argc, argv);
  dc_frame_timestamps_meta_register();

  CommandLineOptions options;
  if (!parse_arguments(argc, argv, options)) {
    print_usage(argv[0]);
    rclcpp::shutdown();
    return 1;
  }

  auto node = std::make_shared<rclcpp::Node>("stereo_alignment");
  const std::string &path = options.config_file;
  if (!std::filesystem::exists(path)) {
    RCLCPP_ERROR(node->get_logger(), "Config file does not exist: %s",
                 path.c_str());
    rclcpp::shutdown();
    return 1;
  }

  Json::Value root;
  if (!dvrk_data::Config::load_from_file(path, root)) {
    rclcpp::shutdown();
    return 1;
  }

  if (!dvrk_data::Config::check_type(root, "dvrk_data:stereo_alignment@1.0.0",
                              path)) {
    rclcpp::shutdown();
    return 1;
  }

  dvrk_data::AppConfig cfg;
  try {
    cfg = dvrk_data::Config::parse_app_config(root);
    if (!options.input.empty()) cfg.stereo.gst_input = options.input;
    const auto loaded_color = dvrk_data::load_stereo_color_adjustment(cfg, path, options.color_file);
    RCLCPP_INFO(node->get_logger(), "Color adjustment: %s", loaded_color.empty() ? "neutral (no shared file)" : loaded_color.c_str());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  if (!cfg.left.gst_input.empty() || !cfg.right.gst_input.empty()) {
    RCLCPP_ERROR(node->get_logger(), "Only combined side-by-side stereo is supported; use root gst_input or -i/--input");
    rclcpp::shutdown(); return 1;
  }
  if (cfg.stereo.gst_input.empty())
    cfg.stereo.gst_input = dvrk_gst::make(dvrk_gst::ROLE_STEREO_SOURCE, "stereo");

  if ((!cfg.auto_camera_size &&
       (cfg.original_width <= 0 || cfg.original_height <= 0)) ||
      cfg.crop_width <= 0 || cfg.crop_height <= 0) {
    RCLCPP_ERROR(node->get_logger(),
                 "Config '%s' must provide camera.size as auto or positive dimensions, "
                 "and positive crop dimensions",
                 cfg.name.c_str());
    rclcpp::shutdown();
    return 1;
  }

  if (!cfg.stereo.gst_output_specified)
    cfg.stereo.gst_output = dvrk_gst::make(
        dvrk_gst::ROLE_STEREO_ALIGNMENT, "stereo");
  cfg.stereo.gst_input = dvrk_gst::build_input(cfg.stereo.gst_input, dvrk_gst::ROLE_STEREO_SOURCE);
  dvrk_video::Size calibrated_size{cfg.original_width, cfg.original_height};
  const std::vector<std::pair<const char *, std::string>> inputs{{"stereo", cfg.stereo.gst_input}};
  for (const auto &input : inputs) {
    RCLCPP_INFO(node->get_logger(), "Waiting for %s camera dimensions", input.first);
    const auto result = dvrk_video::probe_input_size(
        input.second, [] { return rclcpp::ok(); },
        [&] { RCLCPP_INFO(node->get_logger(), "Waiting for %s video caps", input.first); });
    if (!result.error.empty()) {
      RCLCPP_ERROR(node->get_logger(), "Cannot detect %s camera size: %s",
                   input.first, result.error.c_str());
      rclcpp::shutdown();
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "%s camera negotiated %s", input.first,
                dvrk_video::describe(result.size).c_str());
    dvrk_video::Size eye_size = result.size;
    if (input.first == std::string("stereo")) {
      if (eye_size.width < 2 || eye_size.width % 2) {
        RCLCPP_ERROR(node->get_logger(), "Stereo input width must be even");
        rclcpp::shutdown(); return 1;
      }
      eye_size.width /= 2;
    }
    if (cfg.auto_camera_size && calibrated_size.width == 0) {
      calibrated_size = eye_size;
      cfg.original_width = eye_size.width;
      cfg.original_height = eye_size.height;
    }
    if (eye_size != calibrated_size) {
      RCLCPP_ERROR(node->get_logger(),
                   "%s camera is %s, calibration expects %s; update camera.size, crop, and shifts before restarting stereo_alignment",
                   input.first, dvrk_video::describe(eye_size).c_str(),
                   dvrk_video::describe(calibrated_size).c_str());
      rclcpp::shutdown();
      return 1;
    }
  }
  if (!cfg.stereo.gst_output.empty() &&
      dvrk_gst::resolve(cfg.stereo.gst_output).empty()) {
    RCLCPP_ERROR(node->get_logger(), "Invalid root gst_output: %s",
                 cfg.stereo.gst_output.c_str());
    rclcpp::shutdown();
    return 1;
  }
  if (cfg.stereo.gst_output.empty()) {
    RCLCPP_INFO(node->get_logger(), "stereo gst output disabled");
  } else {
    RCLCPP_INFO(node->get_logger(), "stereo gst output: %s",
                cfg.stereo.gst_output.c_str());
  }

  const std::string pipeline_string =
      build_pipeline_string(cfg);
  if (!dc_stereo::validate_pipeline(pipeline_string, node->get_logger(),
                                    "stereo_alignment")) {
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "GStreamer pipeline string:\n%s",
              pipeline_string.c_str());

  GError *error = nullptr;
  GstElement *pipeline = gst_parse_launch(pipeline_string.c_str(), &error);
  if (error != nullptr || pipeline == nullptr) {
    RCLCPP_ERROR(node->get_logger(), "Failed to create pipeline: %s",
                 error && error->message ? error->message : "unknown");
    if (error != nullptr) {
      g_error_free(error);
    }
    if (pipeline != nullptr) {
      gst_object_unref(pipeline);
    }
    rclcpp::shutdown();
    return 1;
  }

  EyeInputState left_input{true}, right_input{false};
  add_probe(pipeline, "__left_src_q__", input_timestamp_probe_cb, &left_input);
  add_probe(pipeline, "__right_src_q__", input_timestamp_probe_cb, &right_input);
  const int eye_w = cfg.preserve_size ? cfg.original_width :
      normalize_eye_size_for_even_crop(cfg.original_width, cfg.crop_width);
  const int eye_h = cfg.preserve_size ? cfg.original_height :
      normalize_eye_size_for_even_crop(cfg.original_height, cfg.crop_height);
  dvrk_video::LatestVideoSpec spec;
  spec.name = "__stereo_mix__";
  spec.width = 2 * eye_w;
  spec.height = eye_h;
  spec.stage = dvrk_video::OutputStage::Alignment;
  spec.inputs = {
      {"__latest_left__", 0, 0, eye_w, eye_h, dvrk_video::CameraContent::Left},
      {"__latest_right__", eye_w, 0, eye_w, eye_h, dvrk_video::CameraContent::Right}};
  dvrk_video::LatestVideoMixers latest;
  std::string latest_error;
  if (!latest.start(pipeline, {spec}, latest_error)) {
    RCLCPP_ERROR(node->get_logger(), "%s", latest_error.c_str());
    gst_object_unref(pipeline); rclcpp::shutdown(); return 1;
  }

  std::atomic_bool video_caps_failed{false};
  auto make_monitor = [&](const char *side) {
    dvrk_video::CapsMonitor monitor;
    monitor.label = std::string("stereo_alignment ") + side + " camera";
    monitor.expected = calibrated_size;
    monitor.on_error = [&](const std::string &message) {
      video_caps_failed = true;
      RCLCPP_ERROR(node->get_logger(), "%s; recalibrate for the detected size",
                   message.c_str());
      g_idle_add([](gpointer) -> gboolean {
        if (dc_stereo::g_main_loop) g_main_loop_quit(dc_stereo::g_main_loop);
        return G_SOURCE_REMOVE;
      }, nullptr);
    };
    return monitor;
  };
  auto left_caps = make_monitor("left");
  auto right_caps = make_monitor("right");
  auto stereo_caps = make_monitor("stereo");
  stereo_caps.expected.width *= 2;
  if (!dvrk_video::add_caps_monitor(pipeline, "__raw_stereo_q__", &stereo_caps)) {
    latest.stop(); gst_object_unref(pipeline); rclcpp::shutdown(); return 1;
  }
  if (!dvrk_video::add_caps_monitor(pipeline, "__left_src_q__", &left_caps) ||
      !dvrk_video::add_caps_monitor(pipeline, "__right_src_q__", &right_caps)) {
    RCLCPP_ERROR(node->get_logger(), "Cannot monitor stereo alignment input caps");
    gst_object_unref(pipeline);
    rclcpp::shutdown();
    return 1;
  }

  const int status = dc_stereo::run_pipeline(
      pipeline, node, "stereo_alignment",
      "Stereo alignment background pipeline started");
  latest.stop();
  gst_object_unref(pipeline);
  rclcpp::shutdown();
  return video_caps_failed ? 1 : status;
}
