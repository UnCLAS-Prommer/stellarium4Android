// SPDX-License-Identifier: GPL-2.0-or-later
#include "LabelMgr.hpp"
#include "StelApp.hpp"
#include "StelModuleMgr.hpp"
#include "StelMovementMgr.hpp"
#include "StelProjector.hpp"
#include "StelTranslator.hpp"
#include "pointing/PointingManager.hpp"

#include <cmath>
#include <QDateTime>
#include <QGuiApplication>
#include <QPinchGesture>
#include <QScreen>
#include <QTextLayout>

namespace
{
constexpr int hintDurationMs = 3500;
constexpr int startupTimeoutMs = 5000;
constexpr int calibrationTimeoutMs = 12000;

constexpr double poleThreshold = 0.999999;
constexpr double zoomThreshold = 0.05;
constexpr double dragThresholdPixels = 6.;
} // namespace

void StelMovementMgr::initSensorPointing(const QString& movementGroup)
{
	addAction("actionSensorPointing", movementGroup, N_("Point at the sky"), "sensorPointing");

	connect(core, &StelCore::locationChanged, this, &StelMovementMgr::updatePointingLocation);
	connect(qGuiApp, &QGuiApplication::applicationStateChanged, this,
	        [this](Qt::ApplicationState state)
	        {
			if (!isSensorPointing()) return;

			if (state == Qt::ApplicationActive)
				startPointingSensors();
			else
				pointing->stopSensors();
		});
}

void StelMovementMgr::showPointingHint(const QString& message)
{
	auto* labels = GETSTELMODULE(LabelMgr);
	for (int id : std::as_const(pointingHints))
		labels->deleteLabel(id);
	pointingHints.clear();
	const auto viewport = core->getCurrentStelProjectorParams().viewportXywh;
	auto font = QGuiApplication::font();
	font.setPixelSize(StelApp::getInstance().getScreenFontSize() + 2);
	QTextLayout layout(message, font);
	layout.beginLayout();
	int y = viewport[3] / 5;
	for (auto line = layout.createLine(); line.isValid(); line = layout.createLine())
	{
		line.setLineWidth(viewport[2] * 0.9);
		const int x = qRound((viewport[2] - line.naturalTextWidth()) / 2);
		pointingHints << labels->labelScreen(message.mid(line.textStart(), line.textLength()), x, y, true,
		                                     font.pixelSize(), "#99FF99", true, hintDurationMs);
		y += qRound(line.height());
	}
	layout.endLayout();
}

void StelMovementMgr::setSensorPointing(bool enabled)
{
	if (enabled == isSensorPointing()) return;
	if (enabled)
	{
		pointing = std::make_unique<Pointing::PointingManager>(Pointing::createSensorProvider());
		startPointingSensors();
		if (!isSensorPointing()) return;
		setFlagTracking(false);
		setFlagLockEquPos(false);
		flagAutoMove = false;
		move.targetObject.clear();
	}
	else
	{
		pointing.reset();
		// Keep the final direction, but restore the mount's normal roll away from its poles.
		if (std::abs(viewDirectionMountFrame[2]) < poleThreshold) setViewUpVector(Vec3d(0., 0., 1.));
	}
	emit sensorPointingChanged(enabled);
}

void StelMovementMgr::updatePointingLocation()
{
	if (!isSensorPointing()) return;
	const auto& loc = core->getCurrentLocation();
	if (loc.planetName != "Earth" || !loc.isValid())
	{
		showPointingHint(q_("Select an observing location on Earth first"));
		setSensorPointing(false);
		return;
	}
	// The physical compass follows today's field, not the simulated sky date.
	const QDate today = QDateTime::currentDateTimeUtc().date();
	const double year = today.year() + (today.dayOfYear() - 1.) / today.daysInYear();
	pointing->configureMagneticReference(
		Pointing::magneticField(loc.getLatitude(), loc.getLongitude(), loc.altitude, year));
}

void StelMovementMgr::startPointingSensors()
{
	updatePointingLocation();
	if (!isSensorPointing()) return;
	if (!pointing->startSensors())
	{
		showPointingHint(q_("Pointing sensors unavailable"));
		setSensorPointing(false);
		return;
	}
	sensorStartupTimer.start();
}

void StelMovementMgr::updatePointingView()
{
	if (QGuiApplication::applicationState() != Qt::ApplicationActive) return;

	const bool starting = sensorStartupTimer.isValid() && !pointing->isReady();
	if (starting && pointing->isRunning() && sensorStartupTimer.elapsed() < startupTimeoutMs) return;
	if (!pointing->isRunning() || starting)
	{
		showPointingHint(q_("Pointing sensors unavailable"));
		setSensorPointing(false);
		return;
	}
	if (sensorStartupTimer.isValid())
	{
		sensorStartupTimer.invalidate();
		calibrationTimer.start();
		showPointingHint(q_("Calibrating north… Hold the phone steady, away from magnets."));
	}
	const auto* screen = QGuiApplication::primaryScreen();
	const int rotation = screen->angleBetween(screen->orientation(), screen->nativeOrientation());
	Pointing::Pose pose;
	if (!pointing->pose(rotation / 90, pose))
	{
		if (calibrationTimer.isValid() && calibrationTimer.elapsed() > calibrationTimeoutMs)
		{
			showPointingHint(q_("Calibration failed. Move away from metal, wave the phone in a figure "
			                    "eight and retry."));
			setSensorPointing(false);
		}
		return;
	}
	if (calibrationTimer.isValid())
	{
		calibrationTimer.invalidate();
		showPointingHint(q_("Drag with two fingers to align the sky"));
	}
	// True east/north/up -> Stellarium south/east/up. Transform both axes
	// so the view follows display roll even when looking straight up.
	auto toJ2000 = [this](const QVector3D& v)
	{
		Vec3d local(-v.y(), v.x(), v.z());
		local.normalize();
		return core->altAzToJ2000(local, StelCore::RefractionOff);
	};
	setViewUpVectorJ2000(toJ2000(pose.up));
	setViewDirectionJ2000(toJ2000(pose.forward));
}

qreal StelMovementMgr::handlePointingGesture(const QPinchGesture& pinch)
{
	isDragging = false;
	touchMouseClickCancelled = true;
	if (pinch.state() == Qt::GestureStarted)
	{
		pointingGesture = PointingGesture::Undecided;
		gestureStart = pinch.centerPoint();
	}
	QPointF delta = pinch.centerPoint() - pinch.lastCenterPoint();
	if (pointingGesture == PointingGesture::Undecided)
	{
		delta = pinch.centerPoint() - gestureStart;
		if (std::abs(pinch.totalScaleFactor() - 1.) > zoomThreshold)
		{
			pointingGesture = PointingGesture::Zoom;
			// Include the initial motion used to distinguish a pinch from a drag.
			return pinch.totalScaleFactor();
		}
		else if (delta.manhattanLength() > dragThresholdPixels)
			pointingGesture = PointingGesture::Drag;
		else
			return 0.;
	}
	if (pointingGesture == PointingGesture::Zoom) return pinch.scaleFactor();
	const auto proj = core->getProjection(StelCore::FrameAltAz);
	const double radiansPerPixel = proj->getDevicePixelsPerPixel() / proj->getPixelPerRadAtCenter();
	const auto& params = core->getCurrentStelProjectorParams();
	// Qt drag deltas are in pixels, positive right/down. Undo projector flips first.
	const double dragRight = delta.x() * radiansPerPixel * (params.flipHorz ? -1 : 1);
	const double dragDown = delta.y() * radiansPerPixel * (params.flipVert ? -1 : 1);
	pointing->applyRollPreservingOffset(dragRight, dragDown);
	return 0.;
}
