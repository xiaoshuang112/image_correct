#include "AutoMetering.hpp"
#include <algorithm>
#include <cmath>
#include <map>

namespace metering {
int identifyLight(const std::array<int, 2>& pulses, const std::function<Scores(int, int)>& trial) {
    int selected = -1;
    for (int i = 0; i < 2; ++i) {
        if (pulses[i] < 50 || pulses[i] > 490) throw std::runtime_error("当前脉宽不适合识别光源");
        const auto baseline = trial(i, pulses[i]);
        const auto dim = trial(i, pulses[i] / 3);
        const auto restored = trial(i, pulses[i]);
        int responsive = 0;
        for (int eye = 0; eye < 2; ++eye) {
            const double v = baseline[eye].mean, delta = v - dim[eye].mean;
            if (!(v > 15 && v < 235 && std::abs(restored[eye].mean - v) <= std::max(3., .05 * v)))
                throw std::runtime_error("画面过暗、过亮或不稳定，无法识别光源");
            if (delta >= std::max(8., .15 * v))
                ++responsive;
            else if (std::abs(delta) > std::max(3., .05 * v))
                throw std::runtime_error("光源响应不足，无法可靠识别");
        }
        if (!responsive) continue;
        if (responsive != 2 || selected != -1) throw std::runtime_error("两路光源响应不明确，请核对接线");
        selected = i;
    }
    if (selected < 0) throw std::runtime_error("未检测到共享光源响应");
    return selected;
}

Quality measure(const cv::Mat& image, cv::Rect2d roi) {
    if (image.empty() || !(roi.x >= 0 && roi.y >= 0 && roi.width >= .05 && roi.height >= .05 &&
                           roi.br().x <= 1.000001 && roi.br().y <= 1.000001))
        throw std::runtime_error("测光区域无效");
    const cv::Rect rect(cvRound(roi.x * image.cols), cvRound(roi.y * image.rows), cvRound(roi.width * image.cols),
                        cvRound(roi.height * image.rows));
    auto area = image(rect & cv::Rect({}, image.size()));
    cv::Mat gray;
    if (area.type() == CV_8UC1)
        gray = area;
    else if (area.type() == CV_8UC3)
        cv::cvtColor(area, gray, cv::COLOR_BGR2GRAY);
    else
        throw std::runtime_error("无法评价测光图像格式");
    cv::Scalar mean, deviation;
    cv::meanStdDev(gray, mean, deviation);
    const double dark = cv::countNonZero(gray <= 8) / double(gray.total());
    const double bright = cv::countNonZero(gray >= 248) / double(gray.total());
    Quality q{mean[0]};
    if (dark > .60 || bright > .35 || deviation[0] < 3 || q.mean < 18 || q.mean > 236) return q;
    cv::Mat smooth, edges;
    cv::GaussianBlur(gray, smooth, {3, 3}, .8);
    cv::Laplacian(smooth, edges, CV_32F);
    cv::Scalar edgeMean, edgeDeviation;
    cv::meanStdDev(edges, edgeMean, edgeDeviation);
    const double noise = cv::norm(gray, smooth, cv::NORM_L1) / gray.total();
    q.score = .35 * std::min(1., edgeDeviation[0] / 12.) + .25 * std::min(1., deviation[0] / 55.) +
              .4 * (1. - std::abs(q.mean - 125.) / 130.) - 2 * bright - dark - .05 * std::min(1., noise / 10.);
    return q;
}

Result tune(const std::vector<MeteringState>& devices, int pulse, int down, int up, const Probe& probe) {
    const int n = int(devices.size());
    if (n < 1 || n > 2 || pulse < 0 || pulse > 490 || down < 0 || up < 0 || down > 30 || up > 30 || down % 5 ||
        up % 5)
        throw std::runtime_error("测光参数无效");
    Plan base;
    base.pulse = pulse;
    auto clamp = [](double value, double lo, double hi) {
        if (!(std::isfinite(value) && std::ceil(lo) <= std::floor(hi)))
            throw std::runtime_error("相机无可用测光档位");
        return int(std::clamp(std::round(value), std::ceil(lo), std::floor(hi)));
    };
    auto exposure = [&](int i, double us) {
        return clamp(us, std::max(1., devices[i].minExposure), std::min(10000000., devices[i].maxExposure));
    };
    auto gain = [&](int i, double g) {
        return clamp(g, std::max(0., devices[i].minGain), std::min(10000., devices[i].maxGain));
    };
    auto combined = [&](const Scores& s) {
        const double a = s[0].score, b = s[n - 1].score;
        return std::min(a, b) < 0 ? -1. : .70 * std::min(a, b) + .15 * (a + b);
    };
    for (int i = 0; i < n; ++i) {
        const auto& d = devices[i];
        if (!(d.minExposure > 0 && d.minExposure <= d.exposure && d.exposure <= d.maxExposure &&
              d.minGain <= d.gain && d.gain <= d.maxGain && std::isfinite(d.maxGain) &&
              std::isfinite(d.maxExposure)))
            throw std::runtime_error("无效的曝光或增益范围");
        base.camera[i] = {exposure(i, d.exposure), gain(i, d.gain)};
    }
    // Normalize the starting point independently, before any movement.
    for (int attempt = 0; attempt < 5; ++attempt) {
        const auto q = probe("基准测光", base);
        bool adjusted = false;
        for (int i = 0; i < n; ++i) {
            if (q[i].mean >= 75 && q[i].mean <= 175) continue;
            auto& us = base.camera[i].us;
            int next = exposure(i, us * std::clamp(125. / std::max(q[i].mean, 1.), .25, 4.));
            adjusted |= next != us;
            us = next;
        }
        if (!adjusted) break;
    }
    if (up || down) {
        std::map<int, double> heights;
        auto sample = [&](int z, const char* stage) {
            if (heights.count(z)) return;
            Plan p = base;
            p.z = z;
            const double a = combined(probe(stage, p));
            for (int i = 0; i < n; ++i)
                p.camera[i].us = exposure(i, p.camera[i].us * .8);
            const double b = combined(probe(stage, p));
            heights[z] = std::min(a, b) < 0 ? -1 : (a + b) / 2;
        };
        auto best = [&] {
            int z = 0;
            double high = -1;
            for (auto [offset, q] : heights)
                if (q > high || (q == high && std::abs(offset) < std::abs(z))) {
                    high = q;
                    z = offset;
                }
            if (high < 0) throw std::runtime_error("没有稳定可用的拍照高度");
            return z;
        };
        sample(0, "高度粗调");
        if (heights[0] < 0) throw std::runtime_error("基准画面缺少有效细节，未移动");
        for (int z = up; z >= -down; z -= 5)
            sample(z, "高度粗调");
        const int center = best();
        for (int z = std::max(-down, center - 4); z <= std::min(up, center + 4); ++z)
            sample(z, "高度精调");
        base.z = best();
    }
    // Compare shared light candidates only after each eye has picked its own exposure.
    auto bracket = [&](int width, const char* stage, std::initializer_list<double> factors) {
        Plan p = base;
        p.pulse = width;
        Result best{p, {}};
        for (double factor : factors) {
            for (int i = 0; i < n; ++i)
                p.camera[i].us = exposure(i, base.camera[i].us * factor);
            const auto scores = probe(stage, p);
            for (int i = 0; i < n; ++i)
                if (scores[i].score > best.scores[i].score) {
                    best.scores[i] = scores[i];
                    best.plan.camera[i] = p.camera[i];
                }
        }
        return best;
    };
    auto winner = bracket(pulse, "曝光粗调", {.5, 1, 2});
    if (pulse) {
        for (int width : {175, 275, 375, 490}) {
            if (width == pulse) continue;
            auto r = bracket(width, "共享光源粗调", {.5, 1, 2});
            if (combined(r.scores) > combined(winner.scores)) winner = r;
        }
    }
    if (combined(winner.scores) < 0) throw std::runtime_error("测光未找到可用曝光");
    base = winner.plan;
    for (int delta : {0, -50, 50}) {
        if (delta && (!pulse || base.pulse + delta < 1 || base.pulse + delta > 490)) continue;
        auto r = bracket(base.pulse + delta, "曝光与光源精调", {.8, 1, 1.2});
        if (combined(r.scores) > combined(winner.scores)) winner = r;
    }
    base = winner.plan;
    std::vector<Result> gains;
    for (int level : {-1, 1, 3, 6, 9}) {
        Plan p = base;
        for (int i = 0; i < n; ++i)
            if (level >= 0) p.camera[i].gain = gain(i, level);
        if (std::any_of(gains.begin(), gains.end(), [&](const auto& r) {
                return r.plan.camera[0].gain == p.camera[0].gain && r.plan.camera[1].gain == p.camera[1].gain;
            }))
            continue;
        gains.push_back({p, probe("增益优化", p)});
    }
    for (int i = 0; i < n; ++i) {
        double high = -1;
        for (const auto& r : gains)
            high = std::max(high, r.scores[i].score);
        if (high < 0) throw std::runtime_error("增益试拍未通过");
        winner.scores[i].score = -1;
        for (const auto& r : gains)
            if (r.scores[i].score >= std::max(0., high - .03) &&
                (winner.scores[i].score < 0 || r.plan.camera[i].gain < winner.plan.camera[i].gain)) {
                winner.plan.camera[i] = r.plan.camera[i];
                winner.scores[i] = r.scores[i];
            }
    }
    for (int j = 0; j < 3; ++j) {
        auto check = probe("复拍验证", winner.plan);
        for (int i = 0; i < n; ++i)
            if (check[i].score < 0 || check[i].score < winner.scores[i].score - .15 ||
                std::abs(check[i].mean - winner.scores[i].mean) > 15)
                throw std::runtime_error("测光复拍不稳定，请检查画面与光源");
    }
    return winner;
}
} // namespace metering
