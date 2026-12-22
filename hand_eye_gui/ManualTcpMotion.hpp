#pragma once

#include "NinePointCapture.hpp"
#include "RobotTcp.hpp"

namespace collection {

// Validates an already-read snapshot without performing additional SDK reads.
void checkHeightTargets(RobotHandle handle, const FlangePose& origin, int down, int up,
                        const std::atomic<bool>& cancelled);
enum class LinearFrame { Tcp, Flange };
using TcpPoseCheck = std::function<void(const TcpPose&)>;

// Pure rigid-transform conversion used only for flange IK preflight. The motion
// command itself retains the TCP target and explicit tool for TCP-linear motion.
FlangePose tcpTargetToFlange(const FlangePose& target, const FlangePose& toolOffset);

// Moves the selected tool in base coordinates without changing the active tool.
// Re-reads tool configuration before dispatch; waits on actual selected-TCP pose
// and stationary status. Any exception after dispatch requests stop and rethrows;
// the owner must independently confirmRobotStopped before unlocking operations.
// timeoutMs covers preparation, dispatch and arrival. controlCheck must not read
// the robot; it runs after blocking SDK calls and before dispatch. poseCheck
// receives each existing preflight, final-refresh and arrival snapshot.
void moveSelectedTcpLinear(RobotHandle handle, const QString& name, const FlangePose& target,
    const std::atomic<bool>& cancelled, LineMotionWait wait = {1200, 180000}, MotionTick tick = {},
    double speedMmS = defaultRobotSpeedMmS, MotionTick controlCheck = {}, TcpPoseCheck poseCheck = {},
    LinearFrame frame = LinearFrame::Tcp);

// Absolute axis-space move in J1…J6 degrees. The owner must confirm the robot
// has stopped before unlocking operations, including when this function throws.
void moveJointAngles(RobotHandle handle, const FlangePose& target,
    const std::atomic<bool>& cancelled, LineMotionWait wait = {1200, 180000}, MotionTick tick = {});

} // namespace collection
