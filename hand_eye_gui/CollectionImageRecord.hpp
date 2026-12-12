#pragma once

#include <QString>
#include <opencv2/core.hpp>
#include "utils/collection_undistortion.hpp"

namespace collection {

// Save a raw fused image and, when supplied, a corrected image at the supplied path.
// Return the corrected path when enabled, otherwise the raw path. Failure
// removes files created by this operation; existing files are never replaced.
QString saveCaptureImages(const cv::Mat& raw, const cv::Mat& corrected,
                          const QString& rawPath, const QString& correctedPath, bool saveOriginal = true);

// Reuse only a directory with matching pixel geometry. Prepare its shared
// record before publishing any corrected image, or throw on failure.
QString prepareUndistortedDirectory(const QString& root, const UndistortionGeometry& geometry);

} // namespace collection
