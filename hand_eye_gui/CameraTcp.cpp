#include "CameraTcp.hpp"
#include "utils/calib_transform.hpp"
#include <QFile>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace collection {
namespace {
cv::Mat rigidTransform(const cv::FileNode& node) {
    cv::Mat t;
    node >> t;
    if (t.size() != cv::Size(4, 4) || (t.type() != CV_64F && t.type() != CV_32F) || !cv::checkRange(t))
        throw std::runtime_error("手眼矩阵须为有限的 4×4 浮点矩阵");
    t.convertTo(t, CV_64F);
    const auto r = t(cv::Rect(0, 0, 3, 3));
    if (cv::norm(t.row(3), cv::Mat::eye(4, 4, CV_64F).row(3), cv::NORM_INF) > 1e-8 ||
        cv::norm(r.t() * r, cv::Mat::eye(3, 3, CV_64F), cv::NORM_INF) > 1e-5 ||
        std::abs(cv::determinant(r) - 1) > 1e-5)
        throw std::runtime_error("手眼矩阵不是有效的刚体变换");
    return t;
}
}

QList<CameraTcp> loadCameraTcps(const QString& path, bool stereo, const QString& robotEndpoint) {
    QFile file(path);
    if (!file.exists()) return {};
    if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error("无法打开手眼文件");
    cv::FileStorage fs(file.readAll().toStdString(), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!fs.isOpened()) throw std::runtime_error("无法解析手眼文件");
    const auto field = [&](const char* key) { return QString::fromStdString(fs[key].string()); };
    const auto makeTcp = [](const QString& serial, const QString& eye, const cv::Mat& matrix) {
        CameraTcp tcp{serial, eye, matrix};
        calib_transform::transformToAxisAnglePose(matrix, tcp.offset.data());
        return tcp;
    };
    if (!stereo && fs["T_flange_camera"].empty()) return {};
    if (!fs["robot_endpoint"].empty() && field("robot_endpoint") != robotEndpoint)
        throw std::runtime_error("标定机器人地址不匹配");
    if ((stereo || !fs["passed"].empty()) && (!fs["passed"].isInt() || int(fs["passed"]) != 1))
        throw std::runtime_error("手眼标定未通过");
    if ((stereo || !fs["translation_unit"].empty()) && field("translation_unit") != "m")
        throw std::runtime_error("手眼矩阵平移单位须为米");
    if ((stereo || !fs["transform_convention"].empty()) && field("transform_convention") != "T_A_from_B maps B to A")
        throw std::runtime_error("手眼矩阵变换方向不匹配");
    if (!stereo) {
        const auto serial = field("camera_serial");
        if (serial.trimmed().isEmpty() || !fs["T_base_camera"].empty() ||
            (!fs["mode"].empty() && field("mode") != "eye_in_hand"))
            throw std::runtime_error("单目标定序列号缺失或模式不匹配");
        return {makeTcp(serial, {}, rigidTransform(fs["T_flange_camera"]))};
    }
    if (field("mode") != "eye_in_hand_stereo")
        throw std::runtime_error("双目标定模式不匹配");
    const auto left = QString::fromStdString(fs["left"]["serial"].string());
    const auto right = QString::fromStdString(fs["right"]["serial"].string());
    if (left.trimmed().isEmpty() || right.trimmed().isEmpty() || left == right)
        throw std::runtime_error("双目标定序列号缺失或重复");
    const auto l = rigidTransform(fs["T_flange_from_left"]);
    const auto r = rigidTransform(fs["T_flange_from_right"]);
    if (cv::norm(l, r * rigidTransform(fs["T_right_from_left"]), cv::NORM_INF) > 1e-5)
        throw std::runtime_error("左右目手眼矩阵与双目外参不一致");
    return {makeTcp(left, "左目", l), makeTcp(right, "右目", r)};
}

std::array<double, 6> readFlangePose(RobotHandle handle) {
    std::array<double, 6> pose{}, zero{};
    pose.fill(std::numeric_limits<double>::quiet_NaN());
    const auto result = cr_get_AssignTCP_Pose(handle, zero.data(), pose.data());
    if (result != sucess)
        throw std::runtime_error(QString("法兰位姿读取失败（错误码 %1）").arg(result).toStdString());
    return pose;
}

TcpPose readDisplayTcpPose(RobotHandle handle, const QString& name, const CameraTcp& camera) {
    if (camera.serial.isEmpty()) return readTcpPose(handle, name);
    const auto flange = readFlangePose(handle);
    if (!std::all_of(flange.begin(), flange.end(), [](double n) { return std::isfinite(n); }))
        throw std::runtime_error("法兰位姿包含无效数值");
    TcpPose result;
    result.name = name;
    const auto base = calib_transform::axisAnglePoseToTransform(flange.data());
    calib_transform::transformToAxisAnglePose(base * camera.flangeFromCamera, result.pose.data());
    result.offset = camera.offset;
    return result;
}
}
