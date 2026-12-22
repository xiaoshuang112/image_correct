#pragma once
#include "cameras/AICamera.hpp"
#include <array>
#include <functional>

namespace metering {
struct Setting {
    int us = 0, gain = 0;
};
struct Plan {
    int z = 0, pulse = 0; // BASE offset in mm and shared Line2 duration in us (0 = untouched).
    std::array<Setting, 2> camera{};
};
struct Quality {
    double mean = 0, score = -1;
};
using Scores = std::array<Quality, 2>;
using Probe = std::function<Scores(const char*, const Plan&)>;
struct Result {
    Plan plan;
    Scores scores;
};
// Dimming one output must affect both views. An ambiguous response never binds a camera.
int identifyLight(const std::array<int, 2>& pulses, const std::function<Scores(int, int)>& trial);
Quality measure(const cv::Mat& image, cv::Rect2d roi);
Result tune(const std::vector<MeteringState>& devices, int pulse, int down, int up, const Probe& probe);
} // namespace metering
