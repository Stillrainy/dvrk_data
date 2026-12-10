// SPDX-License-Identifier: MIT
#include "gpu_shader.hpp"
#include <dvrk_data/calibration/stereo_calibrator.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

std::string make_gpu_rectify_shader(
    const dvrk_data::calibration::StereoCalibrationResult &calibration, bool right_eye) {
    cv::Mat camera, distortion, rotation, projection;
    (right_eye ? calibration.K2 : calibration.K1).convertTo(camera, CV_64F);
    (right_eye ? calibration.D2 : calibration.D1).convertTo(distortion, CV_64F);
    (right_eye ? calibration.R2 : calibration.R1).convertTo(rotation, CV_64F);
    (right_eye ? calibration.P2 : calibration.P1).convertTo(projection, CV_64F);

    // Match OpenCV's inverse projection and rotation. The projection's last
    // column is used for triangulation and does not affect the remapping.
    cv::Mat inverse;
    if (cv::invert(projection.colRange(0, 3) * rotation, inverse) == 0.0 ||
        !cv::checkRange(inverse, true, nullptr,
                        -std::numeric_limits<float>::max(), std::numeric_limits<float>::max())) {
        throw std::runtime_error("Invalid inverse projection for GPU rectification");
    }
    std::array<double, 14> d{};
    std::copy_n(distortion.ptr<double>(), distortion.total(), d.begin());

    std::ostringstream shader;
    shader.imbue(std::locale::classic());
    shader << std::scientific << std::setprecision(std::numeric_limits<float>::max_digits10);
    const auto m = [&](int row, int col) { return inverse.at<double>(row, col); };
    shader << R"glsl(#ifdef GL_ES
precision highp float;
#endif
varying vec2 v_texcoord;
uniform sampler2D tex;
uniform float width;
uniform float height;

vec2 source_pixel(vec2 pixel) {
)glsl"
        << "  const mat3 inverse = mat3("
        << m(0, 0) << "," << m(1, 0) << "," << m(2, 0) << ","
        << m(0, 1) << "," << m(1, 1) << "," << m(2, 1) << ","
        << m(0, 2) << "," << m(1, 2) << "," << m(2, 2) << ");\n"
        << "  const vec2 center = vec2(" << camera.at<double>(0, 2) << "," << camera.at<double>(1, 2) << ");\n"
        << "  const vec2 focal = vec2(" << camera.at<double>(0, 0) << "," << camera.at<double>(1, 1) << ");\n"
        << "  const vec3 radial = vec3(" << d[0] << "," << d[1] << "," << d[4] << ");\n"
        << "  const vec3 denominator = vec3(" << d[5] << "," << d[6] << "," << d[7] << ");\n"
        << "  const vec2 tangential = vec2(" << d[2] << "," << d[3] << ");\n"
        << "  const vec2 prism_r2 = vec2(" << d[8] << "," << d[10] << ");\n"
        << "  const vec2 prism_r4 = vec2(" << d[9] << "," << d[11] << ");\n"
        << R"glsl(  vec3 ray = inverse * vec3(pixel, 1.0);
  vec2 xy = ray.xy / ray.z;
  float r2 = dot(xy, xy);
  float ratio = (1.0 + r2 * (radial.x + r2 * (radial.y + r2 * radial.z))) /
      (1.0 + r2 * (denominator.x + r2 * (denominator.y + r2 * denominator.z)));
  vec2 distorted = xy * ratio + 2.0 * xy.x * xy.y * tangential +
      (r2 + 2.0 * xy * xy) * tangential.yx + r2 * (prism_r2 + r2 * prism_r4);
)glsl";
    if (d[12] != 0.0 || d[13] != 0.0) {
        const double cx = std::cos(d[12]), sx = std::sin(d[12]);
        const double cy = std::cos(d[13]), sy = std::sin(d[13]);
        shader << "  const mat3 tilt_rotation = mat3("
            << cy << ",0.0," << sy << "," << sy*sx << "," << cx << "," << -cy*sx
            << "," << -sy*cx << "," << sx << "," << cy*cx << ");\n"
            << "  vec3 tilted = tilt_rotation * vec3(distorted, 1.0);\n"
            << "  distorted = (" << cy*cx << " * tilted.xy - vec2("
            << -sy*cx << "," << sx << ") * tilted.z) / tilted.z;\n";
    }
    shader << R"glsl(  return focal * distorted + center;
}

void main() {
  const vec4 black = vec4(0.0, 0.0, 0.0, 1.0);
  vec2 size = vec2(width, height);
  vec2 source = source_pixel(v_texcoord * size - vec2(0.5));
  if (!all(greaterThan(source, vec2(-1.0))) || !all(lessThan(source, size))) {
    gl_FragColor = black;
    return;
  }
  // Interpolate against black beyond the calibrated image, as cv::remap does.
  vec2 weight = clamp(min(source + vec2(1.0), size - source), 0.0, 1.0);
  vec2 uv = (clamp(source, vec2(0.0), size - vec2(1.0)) + vec2(0.5)) / size;
  gl_FragColor = mix(black, texture2D(tex, uv), weight.x * weight.y);
}
)glsl";
    return shader.str();
}

void configure_gpu_rectify_shader(GstElement *element, const std::string &fragment) {
    auto *pad = gst_element_get_static_pad(element, "sink");
    gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM,
        [](GstPad *sink, GstPadProbeInfo *info, gpointer shader) {
            // GStreamer 1.24 frees the compiled shader on stop but only
            // recompiles a fragment after the source property is set again.
            if (GST_EVENT_TYPE(GST_PAD_PROBE_INFO_EVENT(info)) == GST_EVENT_STREAM_START) {
                auto *filter = gst_pad_get_parent_element(sink);
                g_object_set(filter, "fragment", static_cast<const char *>(shader), nullptr);
                gst_object_unref(filter);
            }
            return GST_PAD_PROBE_OK;
        }, g_strdup(fragment.c_str()), g_free);
    gst_object_unref(pad);
}
