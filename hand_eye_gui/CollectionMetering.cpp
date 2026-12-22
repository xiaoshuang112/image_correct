#include "CollectionController.hpp"
#include "AutoMetering.hpp"
#include "CameraImageProvider.hpp"
#include "DiagnosticLogger.hpp"
#include "ManualTcpMotion.hpp"
#include "config_resolver.hpp"
#include "utils/collection_undistortion.hpp"
#include <QBuffer>
#include <cmath>

namespace {
QString thumbnail(const QImage& image) {
    QBuffer bytes;
    bytes.open(QIODevice::WriteOnly);
    image.scaled(460, 300, Qt::KeepAspectRatio, Qt::SmoothTransformation).save(&bytes, "JPG", 88);
    return "data:image/jpeg;base64," + QString::fromLatin1(bytes.data().toBase64());
}

cv::Rect2d region(QRectF r) {
    if (!(r.width() >= .05 && r.height() >= .05 && r.left() >= 0 && r.top() >= 0 && r.right() <= 1.000001 &&
          r.bottom() <= 1.000001))
        throw std::runtime_error("测光区域无效");
    return {r.x(), r.y(), r.width(), r.height()};
}
} // namespace

int CollectionController::meteringLightCamera() const {
    if (m_lightSerial.isEmpty() || m_lightPulse < 1 || m_lightPulse > 490) return 0;
    if (m_cameraOpened && m_camDeviceSerial == m_lightSerial) return 1;
    return m_dualCameraMode && m_camera2Opened && m_cam2DeviceSerial == m_lightSerial ? 2 : 0;
}

void CollectionController::applySavedLight() {
    const int index = meteringLightCamera();
    if (!index) return;
    const auto& camera = index == 1 ? m_camera : m_camera2;
    try {
        const int previous = camera->lightPulse();
        if (previous == m_lightPulse) return;
        try {
            camera->setLightPulse(m_lightPulse);
        } catch (...) {
            camera->setLightPulse(previous);
            throw;
        }
    } catch (const std::exception& e) {
        setStatus("光源配置未应用，请核对输出 · " + QString::fromUtf8(e.what()));
    }
}

void CollectionController::acceptMetering(bool save) {
    if (m_metering.value("review").toBool() && !m_cancelRequested) {
        int pending = 0;
        m_meteringDecision.compare_exchange_strong(pending, save ? 2 : 1);
    }
}

void CollectionController::startMetering(int lightCamera, int down, int up, bool approved, QRectF roi1,
                                         QRectF roi2) {
    if (m_collectionBusy || m_settingsSaving || m_robotStopUnconfirmed) return;
    const int count = m_dualCameraMode ? 2 : 1;
    const bool moving = down || up;
    const auto session = robotSession();
    if (!m_cameraOpened || !m_camera || !m_previewActive || !m_previewFrameCount || !m_camera1Healthy ||
        (count == 2 && (!m_camera2 || !m_dualCameraReady || !m_camera2Healthy))) {
        setStatus("请先确认所有相机已连接并正常预览");
        return;
    }
    if (lightCamera < (count == 2 ? -1 : 0) || lightCamera > count || down < 0 || up < 0 || down > 30 || up > 30 ||
        down % 5 || up % 5 || (moving && (!session || !approved))) {
        setStatus("请核对光源、机器人连接和本次升降范围");
        return;
    }
    const std::array<std::shared_ptr<AICamera>, 2> cameras{m_camera, m_camera2};
    const std::array<std::shared_ptr<const collection::UndistortionMaps>, 2> maps{m_undistortionMaps,
                                                                                  m_undistortionMaps2};
    const std::array<QString, 2> serials{m_camDeviceSerial, m_cam2DeviceSerial};
    if ((lightCamera > 0 && serials[lightCamera - 1].isEmpty()) ||
        (lightCamera < 0 && (serials[0].isEmpty() || serials[1].isEmpty()))) {
        setStatus("未读到光源相机序列号");
        return;
    }
    const auto pending = m_previewFuture;
    const auto health = m_healthProbeFuture;
    const auto handle = m_robotHandle;
    const int speed = std::min(m_robotSpeedMmS, 10);
    const int active = m_activePreviewCamera - 1;
    const auto size = m_previewDisplaySize;
    m_meteringDecision = 0;
    m_metering = {{"stage", "正在检查测光条件"}};
    beginCollectionOperation();
    setStatus("正在测光 · 试拍不保存");
    const auto sampleTcp = tcpSamplingCallback(session);
    try {
        m_collectionThread = std::thread([=] {
            QString message;
            std::vector<MeteringState> original;
            int source = lightCamera;
            auto light = source > 0 ? cameras[source - 1] : nullptr;
            QString serial;
            int oldPulse = 0, pulse = 0;
            bool changed = false, lightChanged = false, accepted = false;
            metering::Result result;
            std::unique_lock<std::mutex> lock;
            auto check = [&] {
                if (m_cancelRequested) throw std::runtime_error("已取消测光");
            };
            try {
                if (pending.valid()) pending.wait();
                if (health.valid()) health.wait();
                if (moving) {
                    lock = session->acquire(m_cancelRequested);
                    if (!lock.owns_lock()) throw std::runtime_error("机器人已断开或测光取消");
                }
                check();
                const std::array<cv::Rect2d, 2> regions{region(roi1), region(count == 2 ? roi2 : roi1)};
                for (int i = 0; i < count; ++i)
                    original.push_back(cameras[i]->meteringState());
                if (light) oldPulse = pulse = light->lightPulse();
                collection::FlangePose origin{};
                if (moving) {
                    origin = collection::readStationaryFlange(handle);
                    collection::checkHeightTargets(handle, origin, down, up, m_cancelRequested);
                    collection::waitForStableFlange(handle, origin, m_cancelRequested, {}, sampleTcp);
                }
                int z = 0, trials = 0;
                auto pose = [&](int dz) {
                    auto p = origin;
                    p[2] += dz;
                    return p;
                };
                auto stationary = [&] {
                    check();
                    if (moving && !collection::flangeAtTarget(collection::readStationaryFlange(handle), pose(z)))
                        throw std::runtime_error("法兰位姿已变化，测光停止");
                };
                std::array<QImage, 2> before, after;
                auto probe = [&](const char* stage, const metering::Plan& p) {
                    stationary();
                    if (p.z != z) {
                        if (!moving || p.z < -down || p.z > up) throw std::runtime_error("测光高度超出确认范围");
                        QMetaObject::invokeMethod(
                            this,
                            [this, dz = p.z] {
                                if (m_cancelRequested) return;
                                m_metering["stage"] =
                                    QString("正在移动至基准 Z %1%2 mm").arg(dz > 0 ? "+" : "").arg(dz);
                                emit collectionChanged();
                            },
                            Qt::QueuedConnection);
                        m_robotStopUnconfirmed = true;
                        // Split a possible 60 mm traverse at the original height.
                        while (z != p.z) {
                            const int next = std::abs(p.z - z) > 50 ? 0 : p.z;
                            const auto target = pose(next);
                            collection::moveFlangeAlongConfiguredLeg(handle, origin, pose(z), {target},
                                                                     m_cancelRequested, {}, sampleTcp, speed);
                            z = next;
                        }
                        stationary();
                    }
                    if (light && pulse != p.pulse) {
                        lightChanged = true;
                        light->setLightPulse(p.pulse);
                        pulse = p.pulse;
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    check();
                    changed = true;
                    for (int i = 0; i < count; ++i)
                        cameras[i]->setMetering(p.camera[i].us, p.camera[i].gain);
                    metering::Scores scores{};
                    // Drain both streams after each parameter change, even on the inactive preview.
                    for (int pass = 0; pass < 3; ++pass)
                        for (int i = 0; i < count; ++i) {
                            check();
                            auto frame = cameras[i]->captureOneFrame(1000 + p.camera[i].us / 500);
                            if (frame.empty()) throw std::runtime_error("测光取帧失败");
                            if (pass < 2) continue;
                            if (maps[i]) frame = maps[i]->apply(frame);
                            scores[i] = metering::measure(frame, regions[i]);
                            after[i] = makePreviewImage(frame, size);
                            if (!trials) before[i] = after[i];
                            APP_LOG_EVENT_INFO("collection", "metering", "trial",
                                               {{"stage", QString::fromUtf8(stage)},
                                                {"camera", QString::number(i + 1)},
                                                {"z_mm", QString::number(z)},
                                                {"pulse_us", QString::number(pulse)},
                                                {"exposure_us", QString::number(p.camera[i].us)},
                                                {"gain", QString::number(p.camera[i].gain)},
                                                {"score", QString::number(scores[i].score)},
                                                {"mean", QString::number(scores[i].mean)}});
                        }
                    stationary();
                    auto text = QString("%1  ·  第 %2 组  ·  ΔZ %3 mm  ·  %4 μs  ·  G %5")
                                    .arg(QString::fromUtf8(stage))
                                    .arg(++trials)
                                    .arg(z)
                                    .arg(p.camera[active].us)
                                    .arg(p.camera[active].gain);
                    if (pulse) text += QString("  ·  %1%").arg(pulse / 5.);
                    QMetaObject::invokeMethod(
                        this,
                        [this, text, image = after[active]] {
                            if (m_cancelRequested) return;
                            m_metering["stage"] = text;
                            if (m_imageProvider) m_imageProvider->setImage(image);
                            emit frameUpdated();
                            emit collectionChanged();
                        },
                        Qt::QueuedConnection);
                    return scores;
                };
                if (source == -1) {
                    const std::array<int, 2> pulses{cameras[0]->lightPulse(), cameras[1]->lightPulse()};
                    metering::Plan fixed;
                    for (int i = 0; i < 2; ++i)
                        fixed.camera[i] = {qRound(original[i].exposure), qRound(original[i].gain)};
                    const int found = metering::identifyLight(pulses, [&](int index, int width) {
                        if (light != cameras[index]) {
                            light = cameras[index];
                            oldPulse = pulse = pulses[index];
                            lightChanged = false;
                        }
                        fixed.pulse = width;
                        return probe("识别共享光源", fixed);
                    });
                    source = found + 1;
                    light = cameras[found];
                    oldPulse = pulse = pulses[found];
                    lightChanged = false;
                }
                if (light) serial = serials[source - 1];
                result = metering::tune(original, pulse, down, up, probe);
                if (moving) {
                    confirmMotionStopped();
                    lock.unlock();
                }
                check();
                QVariantList eyes;
                for (int i = 0; i < count; ++i) {
                    const auto state = cameras[i]->meteringState();
                    eyes << QVariantMap{{"before", thumbnail(before[i])},
                                        {"after", thumbnail(after[i])},
                                        {"us", qRound(state.exposure)},
                                        {"gain", state.gain},
                                        {"score", result.scores[i].score}};
                }
                QVariantMap review{{"review", true}, {"eyes", eyes},
                                   {"pulse", pulse}, {"source", source},
                                   {"offset", z},    {"height", moving ? QVariant(pose(z)[2]) : QVariant()}};
                QMetaObject::invokeMethod(
                    this,
                    [this, review] {
                        if (!m_cancelRequested) {
                            m_metering = review;
                            emit collectionChanged();
                        }
                    },
                    Qt::QueuedConnection);
                while (!m_meteringDecision && !m_cancelRequested)
                    std::this_thread::sleep_for(std::chrono::milliseconds(40));
                check();
                if (m_meteringDecision == 2) {
                    config_resolver::ConfigUpdates updates;
                    for (int i = 0; i < count; ++i) {
                        updates[i ? "camera2_exposure_us" : "camera_exposure_us"] = result.plan.camera[i].us;
                        updates[i ? "camera2_gain" : "camera_gain"] = result.plan.camera[i].gain;
                    }
                    if (light) {
                        updates["metering_light_serial"] = serial.toStdString();
                        updates["metering_light_us"] = pulse;
                    }
                    std::string error;
                    if (!config_resolver::updateFlatConfigFile(m_appPath + "config.yaml", updates, error))
                        throw std::runtime_error("测光配置保存失败 " + error);
                    message = "测光参数已保存";
                } else
                    message = "本次测光参数已应用";
                accepted = true;
            } catch (const std::exception& e) {
                message = QString::fromUtf8(e.what());
            } catch (...) {
                message = "测光发生未知错误";
            }
            if (moving && m_robotStopUnconfirmed) {
                try {
                    confirmMotionStopped();
                } catch (const std::exception& e) {
                    message += " · " + QString::fromUtf8(e.what());
                }
            }
            if (!accepted && (changed || lightChanged)) {
                if (lightChanged) {
                    try {
                        light->setLightPulse(oldPulse);
                    } catch (...) {
                        message += " · 光源恢复失败";
                    }
                }
                for (int i = 0; i < count; ++i) {
                    try {
                        cameras[i]->setMetering(original[i].exposure, original[i].gain);
                    } catch (...) {
                        message += QString(" · 相机 %1 恢复失败").arg(i + 1);
                    }
                }
                if (moving) message += " · 未自动回位";
            }
            QMetaObject::invokeMethod(
                this,
                [this, message, accepted, count, result, serial] {
                    m_metering.clear();
                    if (accepted) {
                        if (result.plan.pulse) {
                            m_lightPulse = result.plan.pulse;
                            m_lightSerial = serial;
                        }
                        const auto& settings = result.plan.camera;
                        m_cameraExposureUs = m_cameraActualExposureUs = settings[0].us;
                        m_cameraGain = settings[0].gain;
                        emit cameraExposureUsChanged();
                        emit cameraActualExposureUsChanged();
                        if (count == 2) {
                            m_camera2ExposureUs = m_camera2ActualExposureUs = settings[1].us;
                            m_camera2Gain = settings[1].gain;
                            emit camera2ExposureUsChanged();
                            emit camera2ActualExposureUsChanged();
                            emit camera2GainChanged();
                        }
                    }
                    finishCollectionOperation(message);
                },
                Qt::QueuedConnection);
        });
    } catch (const std::exception& e) {
        m_metering.clear();
        finishCollectionOperation(QString::fromUtf8(e.what()));
    }
}
