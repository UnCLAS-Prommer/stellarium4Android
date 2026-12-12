/*
 * Stellarium
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "StelDialogMobile.hpp"
#include "StelCore.hpp"
#include "StelGui.hpp"
#include "StelMainView.hpp"

#include <QAbstractButton>
#include <QShortcut>

StelDialogMobile::~StelDialogMobile()
{
	delete dialog;
}

void StelDialogMobile::setBackButton(QAbstractButton* button)
{
	backButton = button;
	connect(backButton, &QAbstractButton::clicked, this, &StelDialogMobile::mobileBack);
}

void StelDialogMobile::setVisible(bool visible)
{
	if (visible == this->visible())
		return;
	if (!visible)
	{
		dialog->reject();
		return;
	}

	if (!dialog)
	{
		auto& view = StelMainView::getInstance();
		dialog = new QDialog(&view, Qt::Dialog | Qt::FramelessWindowHint);
		dialog->setWindowModality(Qt::WindowModal);
		createDialogContent();

		connect(this, &StelDialog::visibleChanged, &view, &StelMainView::setSkyRenderingPaused);
		auto& app = StelApp::getInstance();
		connect(&app, &StelApp::visionNightModeChanged, this, &StelDialogMobile::updateNightModeProperty);
		updateNightModeProperty(app.getVisionModeNight());

		// Android may leave focus on the sky window until the first tap.
		auto* back = new QShortcut(dialog);
		back->setKeys({QKeySequence(Qt::Key_Back), QKeySequence(Qt::Key_Escape)});
		back->setContext(Qt::ApplicationShortcut);
		back->setAutoRepeat(false);
		connect(back, &QShortcut::activated, this, &StelDialogMobile::mobileBack);
		connect(dialog, &QDialog::finished, this, [this] {
			StelMainView::getInstance().focusSky();
			StelApp::getInstance().getCore()->setClearSkyOnce();
			emit visibleChanged(false);
		});
	}

	if (auto* gui = dynamic_cast<StelGui*>(StelApp::getInstance().getGui()))
		dialog->setStyleSheet(gui->getStelStyle().qtStyleSheet);
	prepareToShow();
	dialog->showFullScreen();
	if (backButton)
		backButton->setFocus();
	emit visibleChanged(true);
}
