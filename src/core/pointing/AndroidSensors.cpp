// SPDX-License-Identifier: GPL-2.0-or-later
#include "AndroidSensors.hpp"
#include <algorithm>
#include <utility>
#include <android/looper.h>
#include <android/sensor.h>

namespace Pointing
{
std::unique_ptr<ISensorProvider> createSensorProvider()
{
	return std::make_unique<AndroidSensors>();
}

AndroidSensors::~AndroidSensors()
{
	stop();
}

bool AndroidSensors::start(std::shared_ptr<ISensorSink> sink)
{
	if (worker) return isRunning();

	// Registration can block. The worker owns only its session sink so it
	// can finish after cancellation without accessing the controller.
	worker = QThread::create([sink = std::move(sink)] { run(*sink); });
	worker->start();
	return worker->isRunning();
}

bool AndroidSensors::isRunning() const
{
	return worker && worker->isRunning();
}

void AndroidSensors::stop()
{
	if (!worker) return;
	worker->requestInterruption();
	// Connect first to cover completion during shutdown. A failed thread
	// creation never emits finished().
	QObject::connect(worker, &QThread::finished, worker, &QObject::deleteLater);
	if (!worker->isRunning()) worker->deleteLater();
	worker = nullptr;
}

void AndroidSensors::run(ISensorSink& sink)
{
	auto* thread = QThread::currentThread();
	auto* manager = ASensorManager_getInstanceForPackage("org.stellarium.stellarium");
	auto* looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
	constexpr int sensorEvents = 1;
	auto* queue = manager && looper
	                      ? ASensorManager_createEventQueue(manager, looper, sensorEvents, nullptr, nullptr)
	                      : nullptr;
	auto listen = [manager, queue](int type, int periodUs)
	{
		const auto* sensor = ASensorManager_getDefaultSensor(manager, type);
		return sensor &&
		       ASensorEventQueue_registerSensor(queue, sensor, std::max(periodUs, ASensor_getMinDelay(sensor)),
		                                        0) == 0;
	};
	const bool ready = queue && listen(ASENSOR_TYPE_GAME_ROTATION_VECTOR, 10000) &&
	                   listen(ASENSOR_TYPE_MAGNETIC_FIELD, 20000);
	if (ready && !thread->isInterruptionRequested()) sink.sensorsReady();

	while (ready && !thread->isInterruptionRequested())
	{
		const int ident = ALooper_pollOnce(50, nullptr, nullptr, nullptr);
		if (ident == ALOOPER_POLL_ERROR) break;
		if (ident != sensorEvents) continue;
		ASensorEvent events[32];
		ssize_t count;
		while (!thread->isInterruptionRequested() &&
		       (count = ASensorEventQueue_getEvents(queue, events, 32)) > 0)
		{
			for (ssize_t i = 0; i < count; ++i)
			{
				const auto& event = events[i];
				switch (event.type)
				{
					case ASENSOR_TYPE_GAME_ROTATION_VECTOR:
						// Android stores x,y,z,w whereas Qt takes the scalar first.
						sink.gameRotation(QQuaternion(event.data[3], event.data[0], event.data[1], event.data[2]),
						                  event.timestamp);
						break;
					case ASENSOR_TYPE_MAGNETIC_FIELD:
						if (event.magnetic.status > ASENSOR_STATUS_UNRELIABLE)
							sink.magnetometer({event.data[0], event.data[1], event.data[2]}, event.timestamp);
						break;
				}
			}
		}
	}
	if (queue) ASensorManager_destroyEventQueue(manager, queue);
}
} // namespace Pointing
