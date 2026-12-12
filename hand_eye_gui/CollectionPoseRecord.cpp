#include "CollectionPoseRecord.hpp"
#include "utils/calib_transform.hpp"
#include <QDir>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLockFile>
#include <QSaveFile>
#include <QRegularExpression>
#include <QStringList>
#include <algorithm>
#include <cmath>

namespace {
constexpr const char* poseKeys[] = {"x", "y", "z", "rx", "ry", "rz"};
constexpr const char* jointKeys[] = {"j1", "j2", "j3", "j4", "j5", "j6"};

QJsonObject poseValues(const double* pose) {
    const bool valid = pose && std::all_of(pose, pose + 6,
        [](double value) { return std::isfinite(value); });
    QJsonObject values;
    for (int i = 0; i < 6; ++i)
        values.insert(poseKeys[i], valid ? QJsonValue(pose[i]) : QJsonValue(QJsonValue::Null));
    return values;
}

QString writeJson(const QString& path, const QJsonObject& object) {
    const QByteArray bytes = QJsonDocument(object).toJson(QJsonDocument::Indented);
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit())
        return file.errorString();
    return {};
}

QString readObject(const QString& path, QJsonObject& object) {
    constexpr qint64 maximumBytes = 64 * 1024;
    const QFileInfo info(path);
    if (!info.isFile()) return "请选择有效的坐标 JSON 文件";
    if (info.size() > maximumBytes) return "坐标文件超过 64 KB";
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return "无法读取坐标文件：" + file.errorString();
    const auto bytes = file.read(maximumBytes + 1);
    if (file.error() != QFileDevice::NoError) return "读取坐标文件失败：" + file.errorString();
    if (bytes.size() > maximumBytes) return "坐标文件超过 64 KB";
    QJsonParseError parseError;
    const auto document = QJsonDocument::fromJson(bytes, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) return "坐标文件不是有效的 JSON 对象";
    object = document.object();
    // QJsonObject keeps only the last duplicate. These records are flat, so
    // each colon outside a JSON string must correspond to a distinct field.
    int fields = 0;
    bool quoted = false;
    for (int i = 0; i < bytes.size(); ++i) {
        const char ch = bytes.at(i);
        if (quoted && ch == '\\') ++i;
        else if (ch == '"') quoted = !quoted;
        else if (!quoted && ch == ':') ++fields;
    }
    if (fields != object.size()) return "坐标文件含重复字段或嵌套对象";
    return {};
}

QString saveStandaloneRecord(const QString& directoryPath, const QString& base,
                             const QJsonObject& values, QString& savedPath) {
    QDir directory(directoryPath);
    if (!QDir().mkpath(directoryPath)) return "无法创建点位保存目录";
    QLockFile lock(directory.filePath(".pose-save.lock"));
    if (!lock.tryLock(0)) return "其他点位正在保存，请重试";
    QString path = directory.filePath(base + ".json");
    for (int i = 2; QFileInfo::exists(path) || QFileInfo(path).isSymLink(); ++i)
        path = directory.filePath(base + "_" + QString::number(i) + ".json");
    const QString error = writeJson(path, values);
    if (!error.isEmpty()) return "坐标文件保存失败：" + error;
    savedPath = path;
    return {};
}
}

namespace collection {
QString loadCoordinateRecord(const QString& path, CoordinateRecord& result) {
    result = {};
    QJsonObject object;
    if (const auto error = readObject(path, object); !error.isEmpty()) return error;
    const bool joint = std::any_of(std::begin(jointKeys), std::end(jointKeys),
        [&](const char* key) { return object.contains(QLatin1String(key)); });
    const bool named = object.contains("tcp_name") || object.contains("tcp_offset");
    if ((joint && named) || object.size() != (named ? 8 : 6))
        return "坐标字段不完整或类型混杂，请核对 JSON 文件";
    QStringList values;
    for (const char* key : (joint ? jointKeys : poseKeys)) {
        const auto value = object.value(QLatin1String(key));
        if (!value.isDouble() || !std::isfinite(value.toDouble()))
            return QString("坐标字段 %1 缺失或不是有效数值").arg(key);
        values << QString::number(value.toDouble(), 'g', 17);
    }
    if (joint) {
        result.kind = "joint";
    } else if (named) {
        const auto name = object.value("tcp_name").toString();
        const auto offset = object.value("tcp_offset").toArray();
        if (name.trimmed().isEmpty() || offset.size() != 6) return "TCP 工具名称或偏移不完整";
        for (int i = 0; i < 6; ++i) {
            if (!offset[i].isDouble() || !std::isfinite(offset[i].toDouble())) return "TCP 工具偏移无效";
            result.offset[i] = offset[i].toDouble();
        }
        result.tcpName = name;
        result.kind = "tcp";
    } else {
        // A bare six-number object does not identify its tool. Only recognize our capture names.
        static const QRegularExpression capture(
            R"(^capture_\d{8}_\d{6}_\d{3}_(?:[0-9a-fA-F]{8}|P\d+)_fused(?:_undistorted)?$)");
        const auto stem = QFileInfo(path).completeBaseName();
        result.kind = capture.match(stem).hasMatch() || stem.startsWith("flan_") ? "flange" : "unmarked";
    }
    result.coordinates = values.join(',');
    return {};
}

QString saveFlangePoseRecords(const QString& imagePath, const double* pose) {
    const bool valid = pose && std::all_of(pose, pose + 6,
        [](double value) { return std::isfinite(value); });
    const QFileInfo image(imagePath);
    const QDir directory = image.dir();
    QStringList warnings;
    const QString error = writeJson(directory.filePath(image.completeBaseName() + ".json"), poseValues(pose));
    if (!error.isEmpty()) warnings << "法兰位姿文件保存失败：" + error;
    const QString matrixPath = directory.filePath("T_base_flange.json");
    if (valid && !QFileInfo::exists(matrixPath)) {
        // Serialise creation across app instances, then recheck: never replace
        // the directory's initial matrix with a later photograph's pose.
        QLockFile lock(matrixPath + ".lock");
        if (!lock.tryLock(0)) {
            warnings << "初始法兰矩阵文件正在写入，本次未重复写入";
        } else if (!QFileInfo::exists(matrixPath)) {
            const cv::Mat matrix = calib_transform::axisAnglePoseToTransform(pose);
            QJsonArray rows;
            for (int row = 0; row < 4; ++row) {
                QJsonArray values;
                for (int col = 0; col < 4; ++col) values.append(matrix.at<double>(row, col));
                rows.append(values);
            }
            const QString error = writeJson(matrixPath, QJsonObject{{"T_base_flange", rows}});
            if (!error.isEmpty()) warnings << "初始法兰矩阵保存失败：" + error;
        }
    }
    return warnings.join("；");
}
QString saveStandaloneTcpPose(const QString& directoryPath, const QString& base, const double* pose,
                             const QString& tcpName, const double* tcpOffset, QString& savedPath) {
    savedPath.clear();
    if (!pose || !std::all_of(pose, pose + 6, [](double v) { return std::isfinite(v); }))
        return "位姿无效，未保存点位";
    if (tcpName.trimmed().isEmpty() || !tcpOffset ||
        !std::all_of(tcpOffset, tcpOffset + 6, [](double v) { return std::isfinite(v); }))
        return "TCP 名称或偏移无效，未保存点位";
    QJsonObject values = poseValues(pose);
    values.insert("tcp_name", tcpName);
    QJsonArray offset;
    for (int i = 0; i < 6; ++i) offset.append(tcpOffset[i]);
    values.insert("tcp_offset", offset);
    return saveStandaloneRecord(directoryPath, base, values, savedPath);
}

QString saveStandaloneJointAngles(const QString& directoryPath, const QString& base,
                                  const double* angles, QString& savedPath) {
    savedPath.clear();
    if (!angles || !std::all_of(angles, angles + 6, [](double value) { return std::isfinite(value); }))
        return "关节角无效，未保存点位";
    QJsonObject values;
    for (int i = 0; i < 6; ++i)
        values.insert(jointKeys[i], angles[i]);
    return saveStandaloneRecord(directoryPath, base, values, savedPath);
}
} // namespace collection
