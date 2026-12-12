/*
 * Stellarium
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "StelDialogMobile.hpp"
#include "StelCore.hpp"
#include "StelGui.hpp"
#include "StelMainView.hpp"

#include <QAbstractButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QScroller>
#include <QScrollPrepareEvent>
#include <QShortcut>

namespace
{
// Both scrollers receive the press. Let the page handle it only if the
// nested viewport under the finger has no content to scroll.
class NestedScrollRouter : public QObject
{
public:
	NestedScrollRouter(QScrollArea* page, QAbstractScrollArea* child)
		: QObject(child), page(page), child(child)
	{
		page->viewport()->installEventFilter(this);
		child->viewport()->installEventFilter(this);
	}

protected:
	bool eventFilter(QObject* watched, QEvent* event) override
	{
		if (event->type() != QEvent::ScrollPrepare)
			return false;

		auto* prepare = static_cast<QScrollPrepareEvent*>(event);
		auto* viewport = child->viewport();
		const bool canScroll = child->verticalScrollBar()->maximum() > 0;
		if (watched == page->viewport())
		{
			const QPoint pos = viewport->mapFrom(page->viewport(), prepare->startPos().toPoint());
			if (!canScroll || !viewport->isVisible() || !viewport->rect().contains(pos))
				return false;
		}
		else if (canScroll)
			return false;

		prepare->ignore();
		return true;
	}

private:
	QScrollArea* page;
	QAbstractScrollArea* child;
};
}

void StelDialogMobile::enableTouchScrolling(QScrollArea* page, const QList<QAbstractScrollArea*>& children)
{
	QScroller::grabGesture(page->viewport(), QScroller::TouchGesture);
	for (auto* child : children)
	{
		QScroller::grabGesture(child->viewport(), QScroller::TouchGesture);
		new NestedScrollRouter(page, child);
	}
}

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
