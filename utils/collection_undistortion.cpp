#include "collection_undistortion.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace collection {

UndistortionCalibration UndistortionCalibration::load(const std::string& path) {
    try {
        // path 是 UTF-8 窄字符串：先按 UTF-8 解码成原生路径读字节，再在内存里解析。
        // cv::FileStorage 按文件名打开时走 ANSI fopen，非 ASCII 名字会被当前 ANSI
        // 代码页（此机器 936/GBK）误解码，从而读不到真正的文件。
        std::ifstream input(std::filesystem::u8path(path), std::ios::binary);
        if (!input) throw std::runtime_error("无法读取手眼标定文件");
        std::ostringstream buffer;
        buffer << input.rdbuf();
        const std::string contents = buffer.str();
        cv::FileStorage file(contents, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        if (!file.isOpened()) throw std::runtime_error("无法读取手眼标定文件");
        UndistortionCalibration result;
        file["camera_matrix"] >> result.cameraMatrix;
        auto coefficients = file["distortion_coefficients"];
        if (coefficients.empty()) coefficients = file["dist_coeffs"];
        coefficients >> result.distortion;
        if (result.cameraMatrix.empty() || result.distortion.empty())
            throw std::runtime_error("手眼文件缺少相机内参或畸变系数，无法去畸变");
        if (result.cameraMatrix.size() != cv::Size(3, 3) || result.cameraMatrix.channels() != 1)
            throw std::runtime_error("相机内参须为 3×3 单通道矩阵");
        const auto count = result.distortion.total();
        if (result.distortion.channels() != 1 ||
            (result.distortion.rows != 1 && result.distortion.cols != 1) ||
            (count != 4 && count != 5 && count != 8 && count != 12 && count != 14))
            throw std::runtime_error("畸变系数须为含 4、5、8、12 或 14 个数值的向量");
        result.cameraMatrix.convertTo(result.cameraMatrix, CV_64F);
        result.distortion = result.distortion.reshape(1, 1);
        result.distortion.convertTo(result.distortion, CV_64F);
        const auto& k = result.cameraMatrix;
        if (!cv::checkRange(k) || !cv::checkRange(result.distortion) ||
            k.at<double>(0, 0) <= 0 || k.at<double>(1, 1) <= 0 ||
            std::abs(k.at<double>(0, 1)) > 1e-9 || std::abs(k.at<double>(1, 0)) > 1e-9 ||
            std::abs(k.at<double>(2, 0)) > 1e-9 || std::abs(k.at<double>(2, 1)) > 1e-9 ||
            std::abs(k.at<double>(2, 2) - 1.0) > 1e-9)
            throw std::runtime_error("相机内参或畸变系数包含无效数值");
        if (!file["distortion_model"].empty()) {
            std::string model; file["distortion_model"] >> model;
            if (model != "opencv_plumb_bob" && model != "plumb_bob" && model != "rational_polynomial")
                throw std::runtime_error("不支持此畸变模型：" + model);
        }
        const bool hasWidth = !file["image_width"].empty();
        const bool hasHeight = !file["image_height"].empty();
        if (hasWidth != hasHeight) throw std::runtime_error("标定分辨率缺少宽度或高度");
        if (hasWidth) {
            file["image_width"] >> result.calibratedSize.width;
            file["image_height"] >> result.calibratedSize.height;
            if (result.calibratedSize.width <= 0 || result.calibratedSize.height <= 0)
                throw std::runtime_error("标定分辨率无效");
        }
        if (!file["camera_serial"].empty()) file["camera_serial"] >> result.cameraSerial;
        return result;
    } catch (const cv::Exception& error) {
        throw std::runtime_error(std::string("手眼文件中的去畸变参数格式无效：") + error.what());
    }
}

void UndistortionCalibration::validateCamera(cv::Size size, const std::string& serial) const {
    if (size.width <= 0 || size.height <= 0 || size.width >= 32767 || size.height >= 32767)
        throw std::runtime_error("相机图像尺寸无效或超出去畸变范围");
    if (!calibratedSize.empty() && size != calibratedSize)
        throw std::runtime_error("标定分辨率 " + std::to_string(calibratedSize.width) + "×" +
            std::to_string(calibratedSize.height) + " 与相机 " + std::to_string(size.width) +
            "×" + std::to_string(size.height) + " 不匹配");
    if (!cameraSerial.empty() && cameraSerial != serial)
        throw std::runtime_error("标定相机序列号与当前相机不匹配");
}

UndistortionMaps::UndistortionMaps(const UndistortionCalibration& calibration,
                                 cv::Size size, const std::string& serial,
                                 PixelProjection projection, CameraOrientation cameraOrientation) {
    calibration.validateCamera(size, serial);
    if (projection == PixelProjection::Invalid)
        throw std::runtime_error("去畸变投影模式无效");
    const bool square = projection == PixelProjection::SquarePixels;
    calibration.cameraMatrix.convertTo(m_geometry.originalCameraMatrix, CV_64F);
    calibration.distortion.convertTo(m_geometry.distortion, CV_64F);
    const cv::Mat& distortion = m_geometry.distortion;
    cv::Mat computation;
    if (square) {
        computation = m_geometry.originalCameraMatrix;
    } else {
        // Historical production stored the calibration intrinsics as float.
        calibration.cameraMatrix.convertTo(computation, CV_32F);
        computation.convertTo(computation, CV_64F);
    }
    cv::Rect validRoi;
    cv::Mat newK;
    // Keep the historical fast path for exact zeros. OpenCV 4.6 insets
    // the sample grid (#23305), which would move already undistorted pixels.
    // Production square pixels always follows the detector's map construction.
    if (!square && cv::countNonZero(distortion) == 0) {
        newK = computation.clone();
        validRoi = cv::Rect(0, 0, size.width, size.height);
    } else {
        newK = cv::getOptimalNewCameraMatrix(
            computation, distortion, size, 1.0, size, square ? nullptr : &validRoi, false);
    }
    if (newK.size() != cv::Size(3, 3) || !cv::checkRange(newK))
        throw std::runtime_error("去畸变输出内参无效");
    cv::Mat output;
    newK.convertTo(output, CV_64F);
    if (square) {
        double& fx = output.at<double>(0, 0);
        double& fy = output.at<double>(1, 1);
        if (fx <= 0 || fy <= 0) throw std::runtime_error("去畸变输出焦距无效");
        fx = fy = std::min(fx, fy);
    }
    {
        cv::Mat x, y;
        cv::initUndistortRectifyMap(computation, distortion,
            cv::Mat(), output, size, CV_32FC1, x, y);
        if (!cv::checkRange(x) || !cv::checkRange(y))
            throw std::runtime_error("去畸变映射包含无效数值");
    }
    cv::initUndistortRectifyMap(computation, distortion,
        cv::Mat(), output, size, kMapType, m_map1, m_map2);
    if (m_map1.type() != CV_16SC2 || m_map2.type() != CV_16UC1 || m_map1.size() != size)
        throw std::runtime_error("去畸变映射类型或尺寸无效");

    m_geometry.computationCameraMatrix = computation;
    m_geometry.outputCameraMatrix = output;
    m_geometry.inputSize = size;
    m_geometry.outputSize = size;
    m_geometry.alpha = 1.0;
    m_geometry.validPixROI = validRoi;
    m_geometry.cropped = false;
    m_geometry.flipHorizontal = false;
    m_geometry.flipVertical = false;
    m_geometry.pixelFrame = square ? kSquarePixelsProjection : kProductionAlpha1PixelFrame;
    m_geometry.projection = projection;
    m_geometry.cameraSerial = serial;
    m_geometry.cameraOrientation = cameraOrientation;
}

cv::Mat UndistortionMaps::apply(const cv::Mat& image) const {
    if (image.empty() || image.size() != m_geometry.inputSize)
        throw std::runtime_error("图像分辨率与去畸变映射不匹配");
    cv::Mat corrected;
    cv::remap(image, corrected, m_map1, m_map2, kInterpolation, kBorder, cv::Scalar(0, 0, 0));
    if (corrected.size() != m_geometry.outputSize)
        throw std::runtime_error("去畸变输出尺寸与输入不一致");
    return corrected;
}

} // namespace collection
