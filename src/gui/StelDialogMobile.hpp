/*
 * Stellarium
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef STELDIALOGMOBILE_HPP
#define STELDIALOGMOBILE_HPP

#include "StelDialog.hpp"

#ifdef STELLARIUM_GUI_MODE_ANDROID
class QAbstractScrollArea;
class QScrollArea;

//! Fullscreen modal dialog for mobile forms displayed outside the graphics scene.
class StelDialogMobile : public StelDialog
{
	Q_OBJECT
public:
	using StelDialog::StelDialog;
	~StelDialogMobile() override;

public slots:
	void setVisible(bool visible) override;

protected:
	//! Call once from createDialogContent() to share navigation with the system Back key.
	void setBackButton(QAbstractButton* button);
	//! Route a flick to the page or the scrollable list or text under the finger.
	void enableTouchScrolling(QScrollArea* page, const QList<QAbstractScrollArea*>& children = {});
	virtual void mobileBack() { close(); }
	//! Reset page navigation before each presentation.
	virtual void prepareToShow() {}

private:
	QAbstractButton* backButton = nullptr;
};
#else
// The same controllers use the standard graphics scene dialog on desktop.
using StelDialogMobile = StelDialog;
#endif

#endif // STELDIALOGMOBILE_HPP
