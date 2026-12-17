// SPDX-License-Identifier: GPL-2.0-or-later
#include "PointingManager.hpp"
#include <QMutex>
#include <utility>

namespace Pointing
{
struct PointingManager::Session final : ISensorSink
{
	QMutex mutex;
	AttitudeEstimator estimator;
	bool ready = false;

	void sensorsReady() override
	{
		QMutexLocker lock(&mutex);
		ready = true;
	}

	void gameRotation(QQuaternion rotation, qint64 timestampNs) override
	{
		QMutexLocker lock(&mutex);
		estimator.gameRotation(rotation, timestampNs);
	}

	void magnetometer(QVector3D field, qint64 timestampNs) override
	{
		QMutexLocker lock(&mutex);
		estimator.magnetometer(field, timestampNs);
	}
};

PointingManager::PointingManager(std::unique_ptr<ISensorProvider> provider)
	: provider(std::move(provider)), session(std::make_shared<Session>())
{
}

PointingManager::~PointingManager()
{
	stopSensors();
}

bool PointingManager::startSensors()
{
	if (isRunning()) return true;
	// Release a worker that exited after an asynchronous registration failure.
	provider->stop();
	// A blocked provider can still deliver samples after stop(). Leave it
	// the old sink and carry the field and manual alignment into the next run.
	auto next = std::make_shared<Session>();
	{
		QMutexLocker lock(&session->mutex);
		next->estimator = session->estimator;
	}
	next->estimator.restart();
	session = std::move(next);
	return provider->start(session);
}

void PointingManager::stopSensors()
{
	provider->stop();
}

bool PointingManager::isRunning() const
{
	return provider->isRunning();
}

bool PointingManager::isReady() const
{
	if (!isRunning()) return false;
	QMutexLocker lock(&session->mutex);
	return session->ready;
}

void PointingManager::configureMagneticReference(MagneticField field)
{
	QMutexLocker lock(&session->mutex);
	session->estimator.configureMagneticReference(field);
}

bool PointingManager::pose(int displayQuarterTurns, Pose& result, qint64 frameTimeNs)
{
	if (!isRunning()) return false;
	QMutexLocker lock(&session->mutex);
	return session->ready && session->estimator.pose(displayQuarterTurns, result, frameTimeNs);
}

void PointingManager::applyRollPreservingOffset(double horizontalRadians, double verticalRadians)
{
	if (!isRunning()) return;
	QMutexLocker lock(&session->mutex);
	session->estimator.applyRollPreservingOffset(horizontalRadians, verticalRadians);
}
} // namespace Pointing
