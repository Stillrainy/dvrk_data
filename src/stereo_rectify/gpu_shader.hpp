// SPDX-License-Identifier: MIT
#ifndef DVRK_DATA_GPU_RECTIFY_SHADER_HPP
#define DVRK_DATA_GPU_RECTIFY_SHADER_HPP

#include <gst/gst.h>
#include <string>

namespace dvrk_data::calibration {
struct StereoCalibrationResult;
}

std::string make_gpu_rectify_shader(
    const dvrk_data::calibration::StereoCalibrationResult &calibration, bool right_eye);
void configure_gpu_rectify_shader(GstElement *element, const std::string &fragment);

#endif
