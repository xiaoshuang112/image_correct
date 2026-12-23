#pragma once

#include "RobotTcp.hpp"
#include <opencv2/core.hpp>

namespace collection {
struct CameraTcp {
    QString serial;
    QString eye;
    cv::Mat flangeFromCamera;  // metres, optical frame -> flange
    std::array<double, 6> offset{};  // mm, axis-angle degrees for saved records
};

// Read both eyes from one snapshot of the stereo calibration.
QList<CameraTcp> loadCameraTcps(const QString& path, bool stereo, const QString& robotEndpoint);
std::array<double, 6> readFlangePose(RobotHandle handle);
TcpPose readDisplayTcpPose(RobotHandle handle, const QString& name, const CameraTcp& camera);
}
