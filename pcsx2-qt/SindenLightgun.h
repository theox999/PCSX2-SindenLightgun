// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <QtCore/QJsonObject>
#include <QtCore/QString>
class QWidget;
class ControllerSettingsWindow;
namespace SindenLightgun
{
	void Initialize();
	void Shutdown();
	void Refresh();
	void SetSettingsActive(bool active, unsigned player = 0);
	void CameraCheck(unsigned player = 0);
	void Reconnect(unsigned player = 0);
	QJsonObject Status(unsigned player = 0);
	QString Text(const char* english);
	QWidget* CreateSettingsPage(QWidget* parent, ControllerSettingsWindow* window, unsigned player = 0);
} // namespace SindenLightgun
