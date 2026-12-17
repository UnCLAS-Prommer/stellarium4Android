// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "AttitudeEstimator.hpp"
#include "ISensorProvider.hpp"

namespace Pointing
{
//! Lifecycle and view operations run on the owner thread. Sensor callbacks
//! update the estimator independently of the render frame rate.
class PointingManager final
{
public:
	explicit PointingManager(std::unique_ptr<ISensorProvider> provider);
	Q_DISABLE_COPY(PointingManager)
	~PointingManager();

	bool startSensors();
	void stopSensors();
	bool isRunning() const;
	bool isReady() const;
	//! Configure the expected local magnetic field for calibration.
	//! Call before starting sensors and whenever the observing location changes.
	void configureMagneticReference(MagneticField field);
	bool pose(int displayQuarterTurns, Pose& result, qint64 frameTimeNs = 0);
	void applyRollPreservingOffset(double horizontalRadians, double verticalRadians);

private:
	struct Session;
	std::unique_ptr<ISensorProvider> provider;
	std::shared_ptr<Session> session;
};
} // namespace Pointing
