// SPDX-License-Identifier: GPL-2.0-or-later
#include "AttitudeEstimator.hpp"
#include <algorithm>
#include <cmath>

namespace Pointing
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double radiansPerDegree = pi / 180.;
constexpr double second = 1.e-9;
const QVector3D screenUp(0, 1, 0);
const QVector3D screenNormal(0, 0, 1);
const QVector3D zenith(0, 0, 1);
constexpr double minimumHorizontal = 0.15; // Limit pan sensitivity near the zenith and nadir.

} // namespace

void AttitudeEstimator::restart()
{
	// A new game rotation session may choose a different horizontal reference.
	// Keep the user's alignment in true horizon coordinates.
	calibrated = false;
	history.clear();
	screenToHorizon = QQuaternion(0, 0, 0, 0);
	calibrationSampleCount = 0;
	lastRotationTimeNs = lastMagneticTimeNs = calibrationStartTimeNs = 0;
}

void AttitudeEstimator::gameRotation(QQuaternion rotation, qint64 timestampNs)
{
	if (timestampNs <= lastRotationTimeNs || !std::isfinite(rotation.lengthSquared()) || rotation.isNull()) return;
	deviceToGame = rotation.normalized();
	lastRotationTimeNs = timestampNs;
	history.push_back({timestampNs, deviceToGame});
	// Half a second covers typical preview latency even in dim light.
	while (history.front().timeNs < timestampNs - 500'000'000 || history.size() > 128)
		history.pop_front();
}

void AttitudeEstimator::magnetometer(QVector3D deviceMagneticField, qint64 timestampNs)
{
	if (timestampNs <= lastMagneticTimeNs || !lastRotationTimeNs ||
	    std::abs(timestampNs - lastRotationTimeNs) > 100'000'000)
		return;

	// Both measurements use natural device axes. Project the field into the
	// gravity-aligned game frame before measuring its horizontal bearing.
	const auto gameMagneticField = deviceToGame.rotatedVector(deviceMagneticField);
	const double horizontalFieldStrength = std::hypot(gameMagneticField.x(), gameMagneticField.y());
	const double measuredInclination = std::atan2(-gameMagneticField.z(), horizontalFieldStrength);
	if (!(horizontalFieldStrength > 4. && std::abs(deviceMagneticField.length() - expectedField.strength) < 12. &&
	      std::abs(measuredInclination - expectedField.inclination) < 16. * radiansPerDegree))
		return;

	const double dt = (timestampNs - lastMagneticTimeNs) * second;
	lastMagneticTimeNs = timestampNs;
	const double observedMagneticBearing = std::atan2(gameMagneticField.x(),
	                                                  gameMagneticField.y()); // Use heading from game +Y, clockwise.
	const double bearingError = std::remainder(observedMagneticBearing - magneticBearing, 2. * pi);
	if (!calibrated)
	{
		// Some providers turn their reference frame during initialization even
		// on a motionless phone. Require a stable window, treating q and -q alike.
		if (!calibrationSampleCount || dt > 0.3 || std::abs(bearingError) > 6. * radiansPerDegree ||
		    std::abs(QQuaternion::dotProduct(calibrationStartRotation, deviceToGame)) <
		            std::cos(1. * radiansPerDegree))
		{
			calibrationStartTimeNs = timestampNs;
			calibrationStartRotation = deviceToGame;
			magneticBearing = observedMagneticBearing;
			calibrationSampleCount = 1;
			return;
		}
		magneticBearing += bearingError / ++calibrationSampleCount;
		calibrated = calibrationSampleCount >= 8 && timestampNs - calibrationStartTimeNs >= 1'200'000'000;
		return;
	}

	// Correct only slow yaw drift. A magnetic step must never tilt the sky
	// or cause a large catch-up correction after a period of interference.
	if (std::abs(bearingError) < 12. * radiansPerDegree)
	{
		const double correctionDt = std::min(dt, 0.1);
		const double maxCorrection = 0.25 * radiansPerDegree * correctionDt;
		magneticBearing += std::clamp(bearingError * (1. - std::exp(-correctionDt / 15.)), -maxCorrection,
		                              maxCorrection);
	}
}

bool AttitudeEstimator::getUnalignedScreenToHorizon(QQuaternion& rotation) const
{
	if (screenToHorizon.isNull()) return false;
	rotation = screenToHorizon;
	return true;
}

void AttitudeEstimator::applyRollPreservingOffset(double horizontalRadians, double verticalRadians)
{
	if (screenToHorizon.isNull() || !std::isfinite(horizontalRadians) || !std::isfinite(verticalRadians)) return;

	// Project screen motion onto the azimuth and altitude tangents, including display roll.
	const auto view = alignedScreenRotation();
	const auto forward = view.rotatedVector(-screenNormal);
	const auto up = view.rotatedVector(screenUp);
	const auto horizontalRight = QVector3D::crossProduct(forward, zenith);
	const double horizontal = std::max(minimumHorizontal, double(horizontalRight.length()));
	const double sinRoll = QVector3D::dotProduct(up, horizontalRight) / horizontal;
	const double cosRoll = up.z() / horizontal;
	// A given arc on the sky spans more azimuth at higher elevations.
	azimuthOffset = std::remainder(azimuthOffset +
	                                       (-horizontalRadians * cosRoll + verticalRadians * sinRoll) / horizontal,
	                               2. * pi);
	altitudeOffset = std::clamp(altitudeOffset + horizontalRadians * sinRoll + verticalRadians * cosRoll, -pi / 2,
	                            pi / 2);
}

QQuaternion AttitudeEstimator::alignedScreenRotation() const
{
	const auto aligned = horizonAlignment * screenToHorizon;
	if (azimuthOffset == 0. && altitudeOffset == 0.) return aligned;

	// Rebuild the pitch axis for each sightline. A fixed ENU pitch would become
	// roll when the phone turns to face that axis.
	const auto horizontalRight = QVector3D::crossProduct(aligned.rotatedVector(-screenNormal), zenith);
	const double horizontal = horizontalRight.length();
	// Fade pitch at either pole, where the horizontal axis reverses direction.
	const double taper = std::min(1., horizontal / std::max(minimumHorizontal, std::abs(altitudeOffset)));
	const auto pitch = horizontalRight.isNull()
	                           ? QQuaternion()
	                           : QQuaternion::fromAxisAndAngle(horizontalRight,
	                                                           altitudeOffset * taper / radiansPerDegree);
	const auto yaw = QQuaternion::fromAxisAndAngle(zenith, -azimuthOffset / radiansPerDegree);
	return (yaw * pitch * aligned).normalized();
}

void AttitudeEstimator::applyScreenRotation(const QQuaternion& rotation)
{
	if (screenToHorizon.isNull() || rotation.isNull() || !std::isfinite(rotation.lengthSquared())) return;

	// An explicit 3D adjustment starts from the full displayed pose, including any pan.
	setHorizonAlignment(alignedScreenRotation() * rotation.normalized(), screenToHorizon);
}

void AttitudeEstimator::setHorizonAlignment(const QQuaternion& alignment)
{
	if (!std::isfinite(alignment.lengthSquared()) || alignment.isNull()) return;
	horizonAlignment = alignment.normalized();
	azimuthOffset = altitudeOffset = 0.;
}

void AttitudeEstimator::setHorizonAlignment(const QQuaternion& targetScreenToHorizon,
                                            const QQuaternion& measuredScreenToHorizon)
{
	// At capture, target = alignment * measured. Never use the current screen frame here.
	if (targetScreenToHorizon.isNull() || !std::isfinite(targetScreenToHorizon.lengthSquared()) ||
	    measuredScreenToHorizon.isNull() || !std::isfinite(measuredScreenToHorizon.lengthSquared()))
		return;
	setHorizonAlignment(targetScreenToHorizon.normalized() * measuredScreenToHorizon.normalized().conjugated());
}

void AttitudeEstimator::resetHorizonAlignment()
{
	setHorizonAlignment(QQuaternion());
}

bool AttitudeEstimator::pose(int displayQuarterTurns, Pose& result, qint64 frameTimeNs)
{
	if (!calibrated) return false;

	// Use SLERP to interpolate the device rotation at the requested frame time, if available.
	auto rotation = deviceToGame;
	if (frameTimeNs && frameTimeNs < lastRotationTimeNs && frameTimeNs >= history.front().timeNs)
	{
		const auto next = std::upper_bound(history.begin(), history.end(), frameTimeNs,
		                                   [](qint64 t, const RotationSample& s) { return t < s.timeNs; });
		const auto& prev = *(next - 1);
		const float t = float(frameTimeNs - prev.timeNs) / float(next->timeNs - prev.timeNs);
		rotation = QQuaternion::slerp(prev.rotation, next->rotation, t);
	}

	// Bearings increase clockwise, opposite to positive rotation about +Z.
	const double northCorrectionDegrees = (magneticBearing - expectedField.declination) / radiansPerDegree;
	const auto gameToHorizon = QQuaternion::fromAxisAndAngle(0, 0, 1, northCorrectionDegrees);
	// Clockwise display rotation relative to the device's natural orientation, in 90-degree steps.
	const auto screenToDevice = QQuaternion::fromAxisAndAngle(screenNormal, -90.f * (displayQuarterTurns & 3));
	screenToHorizon = (gameToHorizon * rotation * screenToDevice).normalized();

	const auto alignedRotation = alignedScreenRotation();
	result.forward = alignedRotation.rotatedVector(-screenNormal); // rear camera
	result.up = alignedRotation.rotatedVector(screenUp);
	return true;
}
} // namespace Pointing
