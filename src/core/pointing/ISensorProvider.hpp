// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <QQuaternion>
#include <QVector3D>
#include <memory>

namespace Pointing
{
//! One sink per start. Deliver samples in acquisition order using the same
//! monotonic nanosecond clock and natural display axes (+X right, +Y up, +Z out).
class ISensorSink
{
public:
	virtual ~ISensorSink() = default;
	virtual void sensorsReady() = 0;
	//! Device to gravity-aligned frame (+Z up, arbitrary initial heading).
	virtual void gameRotation(QQuaternion rotation, qint64 timestampNs) = 0;
	//! Magnetic field in microtesla in device axes.
	virtual void magnetometer(QVector3D field, qint64 timestampNs) = 0;
};

class ISensorProvider
{
public:
	virtual ~ISensorProvider() = default;
	//! Start acquisition asynchronously. Report successful registration via sensorsReady().
	virtual bool start(std::shared_ptr<ISensorSink> sink) = 0;
	//! Allow immediate restart even if callbacks to the previous sink are still draining.
	virtual void stop() = 0;
	virtual bool isRunning() const = 0;
};

//! Implemented by the platform backend.
std::unique_ptr<ISensorProvider> createSensorProvider();
} // namespace Pointing
