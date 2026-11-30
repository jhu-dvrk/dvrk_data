// SPDX-License-Identifier: MIT
#ifndef DVRK_DISPLAY_COMMON_CONFIG_HPP
#define DVRK_DISPLAY_COMMON_CONFIG_HPP

#include <json/json.h>

#include <string>
#include <vector>

namespace dvrk_data {

struct SourceConfig {
    std::string gst_input;   // pipeline text or an @ socket reference
    std::string gst_output;  // optional @ socket reference
    bool gst_output_specified = false;  // distinguishes omitted from explicit ""
};

struct ColorAdjustment {
    double brightness = 0.0;
    double contrast = 1.0;
    double saturation = 1.0;
    double hue = 0.0;
};

struct StereoExtraStream {
    std::string left;
    std::string right;
};

struct PipGstInputsConfig {
    std::vector<std::string> monos;
    std::vector<StereoExtraStream> stereos;
    // Fraction of eye height used by the extra streams (0.0–1.0). Default 0.3.
    double scale = 0.3;
};

struct ARConfig {
    bool enabled = false;
    SourceConfig left;
    SourceConfig right;
    SourceConfig stereo;
    bool use_color_key = false;
    int color_key_r = 0;
    int color_key_g = 0;
    int color_key_b = 0;
};

struct AppConfig {
    static constexpr int gap_px = 4;
    std::string name = "dvrk_display";
    std::string dvrk_console_namespace = "console";
    double overlay_alpha = 0.7;

    SourceConfig left;
    SourceConfig right;
    SourceConfig stereo;
    ColorAdjustment left_color;
    ColorAdjustment right_color;
    int original_width = 0;
    int original_height = 0;
    bool auto_eye_size = false;
    bool auto_camera_size = false;
    int crop_width = 0;
    int crop_height = 0;
    int horizontal_shift_px = 0;
    int vertical_shift_px = 0;
    int display_horizontal_offset_px = 0;
    int display_horizontal_shift_px = 0;
    int widget_horizontal_disparity_px = 0;
    bool legacy_display_horizontal_offset = false;
    bool preserve_size = true;
    std::vector<std::string> sinks;
    std::vector<std::string> sink_streams;
    PipGstInputsConfig pip_gst_inputs;
    ARConfig ar;
};

class Config {
public:
    static bool load_from_file(const std::string& path, Json::Value& root);
    static bool check_type(const Json::Value& root, const std::string& expected_type, const std::string& path);
    static AppConfig parse_app_config(const Json::Value& root);
};

}  // namespace dvrk_data

#endif
