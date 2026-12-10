// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Johns Hopkins University
#ifndef DVRK_DATA_RECTIFY_PIPELINE_HPP
#define DVRK_DATA_RECTIFY_PIPELINE_HPP
#include <dvrk_data/config.hpp>
#include <opencv2/core.hpp>
#include <string>

enum class RectifyBackend { Cpu, Gpu };

struct RectifyConfig {
    dvrk_data::AppConfig streams;
    std::string calibration_file;
    RectifyBackend backend = RectifyBackend::Cpu;
};
RectifyConfig load_rectify_config(const std::string &path);
std::string build_rectify_pipeline(const RectifyConfig &config, cv::Size eye_size);
#endif
