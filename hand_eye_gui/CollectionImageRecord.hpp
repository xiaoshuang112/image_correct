#pragma once

#include <QString>
#include <opencv2/core.hpp>
#include "utils/collection_undistortion.hpp"

namespace collection {

// Save the corrected image when supplied, otherwise save the original fused image.
// Optionally save both and return the primary image path. Failure
// removes files created by this operation; existing files are never replaced.
QString saveCaptureImages(const cv::Mat& raw, const cv::Mat& corrected,
                          const QString& rawPath, const QString& correctedPath, bool saveOriginal = false);

// Reuse only a directory with matching pixel geometry. Prepare its shared
// record before publishing any corrected image, or throw on failure.
QString prepareUndistortedDirectory(const QString& root, const UndistortionGeometry& geometry);

} // namespace collection
