// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "WorldMagneticModel.hpp"
#include <deque>
#include <QQuaternion>
#include <QVector3D>

namespace Pointing
{
struct Pose
{
	QVector3D forward, up; // true east, north, up
};

//! Device axes follow the natural display (+X right, +Y up, +Z out). Timestamps are
//! monotonic nanoseconds. No render-frame timing enters the sensor fusion.
class AttitudeEstimator
{
public:
	//! Configure the expected local magnetic field for calibration.
	//! Call before starting sensors and whenever the observing location changes.
	void configureMagneticReference(MagneticField value) { expectedField = value; }
	void restart();

	//! rotation maps natural device axes into the gravity-aligned game frame.
	void gameRotation(QQuaternion rotation, qint64 timestampNs);

	//! Magnetic field in µT along the same natural device axes.
	void magnetometer(QVector3D deviceMagneticField, qint64 timestampNs);

	//! displayQuarterTurns counts clockwise 90° steps from the natural display orientation.
	//! Returns the aligned ENU pose and caches the unaligned screen frame for increments.
	//! For camera frames sharing the sensor clock, sample the pose at exposure.
	//! Zero or a timestamp outside the history uses the latest rotation.
	bool pose(int displayQuarterTurns, Pose& result, qint64 frameTimeNs = 0);

	//! Copy the screen-to-ENU rotation cached by the last successful pose(), before horizonAlignment.
	//! Returns false and leaves rotation unchanged until pose() succeeds after startup or restart().
	bool getUnalignedScreenToHorizon(QQuaternion& rotation) const;

	//! Shift the sky in screen coordinates while preserving horizon roll.
	//! Positive horizontalRadians moves the sky right, positive verticalRadians moves it down.
	void applyRollPreservingOffset(double horizontalRadians, double verticalRadians);

	//! *Accumulate* a right-handed view rotation in the current screen frame
	//! (+X right, +Y up, +Z toward the user). Ignored until pose() succeeds after restart().
	void applyScreenRotation(const QQuaternion& rotation);

	//! Replace the full correction, including manual panning, with a rotation in true east/north/up (ENU) axes.
	//! Zero and non-finite inputs are ignored.
	void setHorizonAlignment(const QQuaternion& alignment);

	//! Replace the ENU correction using two screen-to-ENU rotations for the same instant and screen axes.
	//! targetScreenToHorizon is the reference pose (e.g. from a plate solve).
	//! measuredScreenToHorizon is the unaligned rotation saved at capture, even if the device has since moved.
	//! Zero and non-finite inputs leave the existing alignment unchanged.
	void setHorizonAlignment(const QQuaternion& targetScreenToHorizon, const QQuaternion& measuredScreenToHorizon);

	//! Restore identity alignment without restarting magnetic calibration.
	void resetHorizonAlignment();

private:
	QQuaternion alignedScreenRotation() const;
	// Manual offsets in radians follow the local horizon as the phone moves.
	double azimuthOffset = 0., altitudeOffset = 0.;
	MagneticField expectedField{};
	// The game frame has a vertical axis but arbitrary horizontal axes.
	QQuaternion deviceToGame, calibrationStartRotation;
	struct RotationSample
	{
		qint64 timeNs;
		QQuaternion rotation;
	};
	std::deque<RotationSample> history;
	double magneticBearing = 0.; // clockwise from game +Y, radians
	bool calibrated = false;
	qint64 lastRotationTimeNs = 0, lastMagneticTimeNs = 0, calibrationStartTimeNs = 0;
	int calibrationSampleCount = 0;
	QQuaternion horizonAlignment;            // ENU correction applied on the left, retained across restart().
	QQuaternion screenToHorizon{0, 0, 0, 0}; // Last unaligned screen-to-ENU rotation, null until valid.
};
} // namespace Pointing
