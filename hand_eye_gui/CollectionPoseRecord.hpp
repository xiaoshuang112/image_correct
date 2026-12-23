#pragma once

#include <QString>
#include <array>

namespace collection {

struct CoordinateRecord {
    QString kind;  // flange, tcp, joint, or unmarked (requires operator choice)
    QString coordinates;
    QString tcpName;
    std::array<double, 6> offset{};
};
QString loadCoordinateRecord(const QString& path, CoordinateRecord& result);

// Per-image JSON has only x/y/z/rx/ry/rz (mm, axis-angle degrees).
// A null or non-finite pose writes six nulls. Returns an error on write failure.
QString saveFlangePoseRecord(const QString& imagePath, const double* pose);

// Standalone TCP JSON adds tcp_name and the six-value tcp_offset used for this read.
// Units: mm and SDK degrees.
QString saveStandaloneTcpPose(const QString& directory, const QString& base, const double* pose,
                             const QString& tcpName, const double* tcpOffset, QString& savedPath,
                             const QString& cameraSerial = {});
QString saveStandaloneJointAngles(const QString& directory, const QString& base, const double* angles,
                                  QString& savedPath);

} // namespace collection
