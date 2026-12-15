// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "ISensorProvider.hpp"
#include <QThread>

namespace Pointing
{
class AndroidSensors final : public ISensorProvider
{
public:
	AndroidSensors() = default;
	Q_DISABLE_COPY(AndroidSensors)
	~AndroidSensors() override;
	bool start(std::shared_ptr<ISensorSink> sink) override;
	void stop() override;
	bool isRunning() const override;

private:
	static void run(ISensorSink& sink);
	QThread* worker = nullptr;
};
} // namespace Pointing
