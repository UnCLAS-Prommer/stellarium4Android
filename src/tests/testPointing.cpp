// SPDX-License-Identifier: GPL-2.0-or-later
#include "AttitudeEstimator.hpp"
#include "PointingManager.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace
{
using namespace Pointing;
constexpr double rad = 0.017453292519943295;
constexpr qint64 step = 10'000'000;
const QQuaternion upright = QQuaternion::fromAxisAndAngle(1, 0, 0, 90);
const QVector3D north(0, -40, -30);
const MagneticField reference{0., std::atan2(40., 30.), 50.};

void check(bool condition, const char* message)
{
	if (!condition) throw std::runtime_error(message);
}

void near(double actual, double expected, double tolerance = 1.e-5)
{
	if (!(std::abs(actual - expected) <= tolerance))
	{
		std::cerr << "Expected " << expected << ", got " << actual << '\n';
		throw std::runtime_error("Out of tolerance");
	}
}

class MockSensors final : public ISensorProvider
{
public:
	bool start(std::shared_ptr<ISensorSink> target) override
	{
		if (failStart) return false;
		sink = std::move(target);
		return true;
	}
	void stop() override { sink.reset(); }
	bool isRunning() const override { return bool(sink); }

	bool failStart = false;
	std::shared_ptr<ISensorSink> sink;
};

void testPointingManager()
{
	auto provider = std::make_unique<MockSensors>();
	auto* sensors = provider.get();
	PointingManager manager(std::move(provider));
	manager.configureMagneticReference(reference);
	sensors->failStart = true;
	check(!manager.startSensors() && !manager.isRunning(), "Failed start reported success");
	sensors->failStart = false;
	check(manager.startSensors() && !manager.isReady(), "Expected pending registration");
	auto first = sensors->sink;
	check(manager.startSensors() && first == sensors->sink, "Duplicate start replaced the session");
	first->sensorsReady();
	Pose pose;
	check(manager.isReady() && !manager.pose(0, pose), "Registration should precede calibration");
	auto feed = [](ISensorSink& sink, qint64 startTime = 0)
	{
		for (int i = 1; i <= 150; ++i)
		{
			sink.gameRotation(upright, startTime + i * step);
			sink.magnetometer(north, startTime + i * step);
		}
	};
	feed(*first);
	check(manager.pose(0, pose), "Manager failed to calibrate");
	near(pose.forward.y(), 1.);
	manager.applyRollPreservingOffset(10. * rad, 0.);
	check(manager.pose(0, pose), "Missing adjusted pose");
	const auto adjusted = pose.forward;
	near(adjusted.y(), std::cos(10. * rad));

	manager.stopSensors();
	manager.applyRollPreservingOffset(15. * rad, 0.); // Ignore drags while stopped.
	check(!manager.isRunning() && !manager.isReady() && !manager.pose(0, pose), "Stale stopped pose");
	check(manager.startSensors(), "Resume failed");
	first->sensorsReady();
	check(!manager.isReady(), "Late registration reached the new session");
	sensors->sink->sensorsReady();
	feed(*first, 150 * step);
	check(!manager.pose(0, pose), "Previous calibration leaked into the new session");
	feed(*sensors->sink);
	check(manager.pose(0, pose), "Resume lost the magnetic field");
	near((pose.forward - adjusted).length(), 0.);
	sensors->stop(); // Simulate a worker exiting unexpectedly.
	check(!manager.isReady() && !manager.pose(0, pose), "Provider failure left a stale pose");
	check(manager.startSensors() && !manager.isReady(), "Recovery skipped registration");
}

void testModel(const char* path)
{
	std::ifstream values(path);
	int count = 0;
	for (std::string line; std::getline(values, line);)
	{
		if (line.empty() || line.front() == '#') continue;
		std::istringstream row(line);
		double year, km, lat, lon, d, i, h, x, y, z, f;
		check(bool(row >> year >> km >> lat >> lon >> d >> i >> h >> x >> y >> z >> f), "Bad WMM test data");
		const auto field = magneticField(lat, lon, km * 1000., year);
		near(field.declination / rad, d, 0.0051);
		near(field.inclination / rad, i, 0.0051);
		const double strength = field.strength * 1000.;
		const double horizontal = strength * std::cos(field.inclination);
		near(strength, f, 0.01);
		near(horizontal, h, 0.01);
		near(horizontal * std::cos(field.declination), x, 0.01);
		near(horizontal * std::sin(field.declination), y, 0.01);
		near(strength * std::sin(field.inclination), z, 0.01);
		++count;
	}
	check(count == 100, "Missing WMM test cases");
	for (double lat : {-90., 90.})
		check(std::isfinite(magneticField(lat, 20, 0, 2026).declination), "Non-finite polar field");
}

Pose sample(AttitudeEstimator& estimator, int rotation = 0)
{
	Pose pose;
	check(estimator.pose(rotation, pose), "Missing pointing fix");
	near(pose.forward.length(), 1.);
	near(pose.up.length(), 1.);
	near(QVector3D::dotProduct(pose.forward, pose.up), 0.);
	return pose;
}

void calibrate(AttitudeEstimator& estimator, QQuaternion rotation = upright, QVector3D magnetic = north)
{
	estimator.restart();
	for (int i = 1; i <= 150; ++i)
	{
		estimator.gameRotation(i % 2 ? rotation : -rotation, i * step);
		estimator.magnetometer(magnetic, i * step);
		Pose pose;
		if (i <= 120) check(!estimator.pose(0, pose), "Calibrated too early");
	}
	sample(estimator);
}

void testAlignment()
{
	AttitudeEstimator estimator;
	estimator.configureMagneticReference(reference);
	calibrate(estimator);
	near(sample(estimator).forward.y(), 1.);
	near(sample(estimator, 0).up.z(), 1.);
	near(sample(estimator, 1).up.x(), 1.);
	near(sample(estimator, 2).up.z(), -1.);
	near(sample(estimator, 3).up.x(), -1.);
	estimator.configureMagneticReference({7. * rad, reference.inclination, 50.});
	near(sample(estimator).forward.x(), std::sin(7. * rad));
	estimator.applyScreenRotation(QQuaternion::fromAxisAndAngle(0, 1, 0, 10) *
	                           QQuaternion::fromAxisAndAngle(1, 0, 0, 15));
	auto f = sample(estimator).forward;
	near(std::atan2(f.x(), f.y()), -3. * rad);
	near(std::asin(f.z()), 15. * rad);
	// Resume with a different arbitrary yaw, preserving user alignment.
	calibrate(estimator, QQuaternion::fromAxisAndAngle(0, 0, 1, 83) * upright);
	f = sample(estimator).forward;
	near(std::atan2(f.x(), f.y()), -3. * rad);
	near(sample(estimator).forward.z(), std::sin(15. * rad));

	AttitudeEstimator vertical;
	vertical.configureMagneticReference(reference);
	calibrate(vertical, QQuaternion::fromAxisAndAngle(1, 0, 0, 180), {0, -30, 40});
	near(sample(vertical).forward.z(), 1.);
	near(sample(vertical).up.y(), -1.);

	// The phone points at true north, with magnetic north 7 degrees east.
	// A different game-frame yaw and a pitched camera must preserve that fix.
	AttitudeEstimator tilted;
	tilted.configureMagneticReference({7. * rad, reference.inclination, 50.});
	const auto tilt = QQuaternion::fromAxisAndAngle(1, 0, 0, 120);
	const QVector3D field(30 * std::sin(7. * rad), 30 * std::cos(7. * rad), -40);
	calibrate(tilted, QQuaternion::fromAxisAndAngle(0, 0, 1, -110) * tilt, tilt.conjugated().rotatedVector(field));
	const auto pose = sample(tilted);
	near(pose.forward.x(), 0.);
	near(pose.forward.y(), std::cos(30. * rad));
	near(pose.forward.z(), 0.5);
}

void testHorizonAlignment()
{
	AttitudeEstimator estimator;
	estimator.configureMagneticReference(reference);
	const auto roll = QQuaternion::fromAxisAndAngle(0, 0, 1, 90);
	estimator.applyScreenRotation(roll); // No screen frame yet.
	calibrate(estimator);
	near(sample(estimator).up.z(), 1.);

	// ENU +Z turns north to west. Screen +Z then rolls about the sightline.
	estimator.setHorizonAlignment(QQuaternion::fromAxisAndAngle(0, 0, 1, 90));
	estimator.applyScreenRotation(roll);
	const auto rolled = sample(estimator);
	near(rolled.forward.x(), -1.);
	near(rolled.up.y(), -1.);

	// An absolute correction replaces both previous rotations.
	estimator.setHorizonAlignment(QQuaternion::fromAxisAndAngle(1, 0, 0, 30));
	estimator.applyScreenRotation(QQuaternion(0, 0, 0, 0));
	estimator.setHorizonAlignment(QQuaternion(std::numeric_limits<float>::quiet_NaN(), 0, 0, 0));
	near(sample(estimator).forward.z(), 0.5);
	estimator.resetHorizonAlignment();
	near(sample(estimator).forward.y(), 1.);
	near(sample(estimator).up.z(), 1.);
}

void testDelayedAlignment()
{
	AttitudeEstimator estimator;
	estimator.configureMagneticReference(reference);
	QQuaternion capturedRotation;
	check(!estimator.getUnalignedScreenToHorizon(capturedRotation), "Unexpected startup pose");
	calibrate(estimator);

	// T0: a previous correction must not leak into the captured measurement.
	estimator.setHorizonAlignment(QQuaternion::fromAxisAndAngle(0, 0, 1, 45));
	sample(estimator);
	check(estimator.getUnalignedScreenToHorizon(capturedRotation), "Missing capture pose");
	near(std::abs(QQuaternion::dotProduct(capturedRotation, upright)), 1.);
	const auto targetRotation = QQuaternion::fromAxisAndAngle(1, 0, 0, 30) * upright;

	// T1: the phone now faces east. The captured correction rotates about east,
	// so it rolls the current view without moving its center.
	estimator.gameRotation(QQuaternion::fromAxisAndAngle(0, 0, 1, -90) * upright, 151 * step);
	sample(estimator);
	estimator.setHorizonAlignment(targetRotation, capturedRotation);
	const auto current = sample(estimator);
	near(current.forward.x(), 1.);
	near(current.up.y(), -0.5);
	near(current.up.z(), std::cos(30. * rad));

	// Invalid inputs must preserve the correction. Returning to T0 should recover the target.
	estimator.setHorizonAlignment(upright, QQuaternion(0, 0, 0, 0));
	estimator.setHorizonAlignment(QQuaternion(std::numeric_limits<float>::infinity(), 0, 0, 0), upright);
	estimator.gameRotation(upright, 152 * step);
	near(sample(estimator).forward.z(), 0.5);
	estimator.restart();
	check(!estimator.getUnalignedScreenToHorizon(capturedRotation), "Stale capture after restart");
	near(std::abs(QQuaternion::dotProduct(capturedRotation, upright)), 1.);
}

void testHorizonPan()
{
	AttitudeEstimator estimator;
	estimator.configureMagneticReference(reference);
	calibrate(estimator);
	const auto raised = QQuaternion::fromAxisAndAngle(1, 0, 0, 150);
	estimator.gameRotation(raised, 151 * step);
	sample(estimator);
	// At 60 degrees elevation a 10-degree drag spans 20 degrees of azimuth.
	estimator.applyRollPreservingOffset(10. * rad, 0.);
	auto view = sample(estimator);
	near(std::atan2(view.forward.x(), view.forward.y()), -20. * rad);
	near(view.forward.z(), std::sin(60. * rad));
	near(view.up.z(), std::cos(60. * rad));
	estimator.applyRollPreservingOffset(0., -15. * rad);
	view = sample(estimator);
	near(view.forward.z(), std::sin(45. * rad));
	near(view.up.z(), std::cos(45. * rad));

	// Pitch must follow a change in heading instead of becoming roll.
	estimator.gameRotation(QQuaternion::fromAxisAndAngle(0, 0, 1, -90) * upright, 152 * step);
	view = sample(estimator);
	near(std::atan2(view.forward.x(), view.forward.y()), 70. * rad);
	near(view.forward.z(), std::sin(-15. * rad));
	near(view.up.z(), std::cos(15. * rad));

	// Preserve the roll from a previous 3D correction, in all display orientations.
	const auto roll = QQuaternion::fromAxisAndAngle(0, 1, 0, 30);
	estimator.gameRotation(upright, 153 * step);
	for (int rotation = 0; rotation < 4; ++rotation)
	{
		estimator.setHorizonAlignment(roll);
		const auto initial = sample(estimator, rotation);
		for (int i = 0; i < 20; ++i)
			estimator.applyRollPreservingOffset(rad, 0.5 * rad);
		view = sample(estimator, rotation);
		const auto right = QVector3D::crossProduct(view.forward, {0, 0, 1}).normalized();
		near(QVector3D::dotProduct(view.up, right), initial.up.x());
		near(QVector3D::dotProduct(view.up, QVector3D::crossProduct(right, view.forward)), initial.up.z());
	}
	estimator.resetHorizonAlignment();
	near(sample(estimator).forward.y(), 1.);
	near(sample(estimator).up.z(), 1.);

	// Cross the zenith with a manual altitude offset. Neither view axis may flip.
	estimator.applyRollPreservingOffset(0., 5. * rad);
	auto previous = sample(estimator);
	for (int elevation = 1; elevation <= 100; ++elevation)
	{
		estimator.gameRotation(QQuaternion::fromAxisAndAngle(1, 0, 0, 90 + elevation), (153 + elevation) * step);
		view = sample(estimator);
		check((view.up - previous.up).length() < 0.04f, "Pan flipped screen up at zenith");
		check((view.forward - previous.forward).length() < 0.04f, "Pan jumped at zenith");
		near(view.up.x(), 0.);
		previous = view;
	}
}

void testScreenDrag()
{
	for (int rotation = 0; rotation < 4; ++rotation)
	{
		AttitudeEstimator estimator;
		estimator.configureMagneticReference(reference);
		calibrate(estimator);
		// Exactly at the zenith, the screen still defines both drag axes.
		estimator.gameRotation(QQuaternion::fromAxisAndAngle(1, 0, 0, 180), 151 * step);
		const auto initial = sample(estimator, rotation);
		const auto right = QVector3D::crossProduct(initial.forward, initial.up);
		estimator.applyScreenRotation(QQuaternion::fromAxisAndAngle(0, 1, 0, 4));
		estimator.applyScreenRotation(QQuaternion::fromAxisAndAngle(0, 1, 0, 6));
		const auto dragged = sample(estimator, rotation);
		near(QVector3D::dotProduct(dragged.forward, right), -std::sin(10. * rad));
		near(QVector3D::dotProduct(dragged.up, initial.up), 1.);

		estimator.applyScreenRotation(QQuaternion::fromAxisAndAngle(1, 0, 0, 15));
		const auto tilted = sample(estimator, rotation);
		near(QVector3D::dotProduct(tilted.forward, initial.up), std::sin(15. * rad));
		near(QVector3D::dotProduct(tilted.forward, dragged.forward), std::cos(15. * rad));
	}
}

void testPoleCrossing()
{
	AttitudeEstimator estimator;
	estimator.configureMagneticReference(reference);
	calibrate(estimator);
	estimator.applyScreenRotation(QQuaternion::fromAxisAndAngle(1, 0, 0, 5));
	// Sweep through both poles. The correction must neither fade nor reverse.
	for (int elevation = -100; elevation <= 100; ++elevation)
	{
		estimator.gameRotation(QQuaternion::fromAxisAndAngle(1, 0, 0, 90 + elevation), (251 + elevation) * step);
		const auto pose = sample(estimator);
		const double correctedElevation = (elevation + 5) * rad;
		near(pose.forward.y(), std::cos(correctedElevation));
		near(pose.forward.z(), std::sin(correctedElevation));
		near(pose.up.y(), -std::sin(correctedElevation));
		near(pose.up.z(), std::cos(correctedElevation));
	}

	// The same horizon rotation about east leaves an eastward sightline fixed.
	estimator.gameRotation(QQuaternion::fromAxisAndAngle(0, 0, 1, -90) * upright, 352 * step);
	const auto east = sample(estimator);
	near(east.forward.x(), 1.);
	near(east.forward.z(), 0.);
	near(east.up.y(), -std::sin(5. * rad));
}

void testFusion()
{
	AttitudeEstimator estimator;
	estimator.configureMagneticReference(reference);
	calibrate(estimator);
	for (int i = 151; i <= 590; ++i)
	{
		estimator.gameRotation(upright, i * step);
		// Strong magnet, wrong dip and a field rotated horizontally by 90°.
		estimator.magnetometer(i < 200   ? QVector3D(90, 10, 65)
		                    : i < 300 ? QVector3D(0, 40, -30)
		                              : QVector3D(30, -40, 0),
		                    i * step);
	}
	near(sample(estimator).forward.x(), 0.);
	// A quarter turn must work even during a magnetic outage.
	const auto east = QQuaternion::fromAxisAndAngle(0, 0, 1, -90) * upright;
	estimator.gameRotation(east, 591 * step);
	near(sample(estimator).forward.x(), 1.);
	estimator.gameRotation(upright, 590 * step); // stale
	estimator.gameRotation(QQuaternion(0, 0, 0, 0), 592 * step);
	near(sample(estimator).forward.x(), 1.);

	calibrate(estimator);
	for (int i = 151; i <= 350; ++i)
	{
		estimator.gameRotation(upright, i * step);
		estimator.magnetometer({3, -40, -30}, i * step);
	}
	const double drift = sample(estimator).forward.x();
	check(drift < 0. && drift >= -0.5 * rad, "Unbounded or reversed magnetic correction");

	estimator.restart();
	for (int i = 1; i <= 180; ++i)
	{
		estimator.gameRotation(upright, i * step);
		estimator.magnetometer(i % 2 ? north : QVector3D(30, -40, 0), i * step);
	}
	Pose pose;
	check(!estimator.pose(0, pose), "Calibrated on unstable compass");

	estimator.restart();
	estimator.gameRotation(upright, step);
	for (int i = 1; i <= 150; ++i)
		estimator.magnetometer(north, i * step);
	check(!estimator.pose(0, pose), "Calibrated on stale game rotation");

	// Reject a rotating startup reference, then lock across the +/-180° seam.
	estimator.restart();
	for (int i = 1; i <= 300; ++i)
	{
		estimator.gameRotation(QQuaternion::fromAxisAndAngle(0, 0, 1, 90.f + i * 0.3f) * upright, i * step);
		estimator.magnetometer(north, i * step);
		check(!estimator.pose(0, pose), "Locked onto a drifting game frame");
	}
	for (int i = 301; i <= 500; ++i)
	{
		estimator.gameRotation(QQuaternion::fromAxisAndAngle(0, 0, 1, 180) * upright, i * step);
		estimator.magnetometer({i % 2 ? 0.1f : -0.1f, -40, -30}, i * step);
	}
	near(sample(estimator).forward.y(), 1., 0.001);
}
} // namespace

int main(int argc, char** argv)
{
	try
	{
		check(argc == 2, "Expected the NOAA WMM test file");
		testModel(argv[1]);
		testPointingManager();
		testAlignment();
		testHorizonAlignment();
		testDelayedAlignment();
		testHorizonPan();
		testScreenDrag();
		testPoleCrossing();
		testFusion();
		std::cout << "WMM2025 (100 cases), alignment and sensor fusion passed\n";
		return 0;
	}
	catch (const std::exception& error)
	{
		std::cerr << error.what() << '\n';
		return 1;
	}
}
