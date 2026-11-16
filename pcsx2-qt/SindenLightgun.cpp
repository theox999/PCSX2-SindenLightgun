// SPDX-License-Identifier: GPL-3.0+
// Independent helpers own each player's device and input mapping.
#include "SindenLightgun.h"
#include "QtHost.h"
#include "MainWindow.h"
#include "pcsx2/Host.h"
#include "pcsx2/Config.h"
#include "pcsx2/SIO/Pad/SindenRuntime.h"
#include "pcsx2/VMManager.h"
#include "common/SettingsInterface.h"
#include <QtCore/QDir>
#include <QtCore/QFileInfo>
#include <QtCore/QJsonArray>
#include <QtCore/QJsonDocument>
#include <QtCore/QLocale>
#include <QtCore/QProcess>
#include <QtCore/QTimer>
#include <QtCore/QDateTime>
#include <QtGui/QScreen>
#include <QtWidgets/QApplication>
#include <array>

#ifdef _WIN32
#include "common/RedtapeWindows.h"
#endif

namespace SindenLightgun
{
	struct PlayerHost
	{
		QProcess* process = nullptr;
		QByteArray incoming, configuration;
		QJsonObject state;
		qint64 restart_after = 0;
	};
	static std::array<PlayerHost, 2> hosts;
	static QTimer* refresh_timer = nullptr;
	static bool closing = false;
	static int settings_player = -1;

#ifdef _WIN32
	static HANDLE instance_marker = nullptr;
	static HANDLE game_marker = nullptr;
	static HANDLE hardware_mutex = nullptr;
	static bool owns_hardware = false;
	static qint64 release_deadline = 0;
	static constexpr wchar_t GAME_MARKER_NAME[] = L"Local\\PCSX2.SindenLightgun.Game";

	static std::wstring InstanceName(DWORD pid)
	{
		return L"Local\\PCSX2.SindenLightgun.Instance." + std::to_wstring(pid);
	}

	static bool OtherInstanceHasPriority(bool playing)
	{
		if (!playing)
		{
			const HANDLE game = OpenEventW(SYNCHRONIZE, FALSE, GAME_MARKER_NAME);
			if (game)
			{
				CloseHandle(game);
				return true;
			}
		}

		DWORD pid = 0;
		GetWindowThreadProcessId(GetForegroundWindow(), &pid);
		if (!pid || pid == GetCurrentProcessId())
			return false;

		const HANDLE marker = OpenEventW(SYNCHRONIZE, FALSE, InstanceName(pid).c_str());
		if (!marker)
			return false;
		const bool has_priority = !playing || WaitForSingleObject(marker, 0) == WAIT_OBJECT_0;
		CloseHandle(marker);
		return has_priority;
	}
#endif

	static void MigrateButtonDefaults()
	{
		bool changed = false;
		{
			auto lock = Host::GetSettingsLock();
			SettingsInterface* si = Host::Internal::GetBaseSettingsLayer();
			constexpr unsigned old_defaults[] = {1u << 30, 1u << 29, 1u << 28, 1u << 19, 1u << 16};
			for (unsigned port = 0; port < 2; port++)
			{
				const char* section = Pad::SindenSection(port);
				bool old_default = true;
				for (unsigned i = 0; i < 5; i++)
					old_default &= si->GetUIntValue(section, QString("GunConButton%1").arg(i).toUtf8().constData(), 0u) == old_defaults[i];
				for (unsigned i = 0; i < 5; i++)
				{
					const auto key = QString("GunConButton%1").arg(i).toStdString();
					const unsigned action = si->GetUIntValue(section, key.c_str(), Pad::SindenGunDefaults[i]);
					if (old_default || action == (1u << 17) || action == (1u << 18))
					{
						si->SetUIntValue(section, key.c_str(), Pad::SindenGunDefaults[i]);
						changed = true;
					}
				}
			}
		}
		if (changed)
			Host::CommitBaseSettingChanges();
	}
	QString Text(const char* english)
	{
		return QCoreApplication::translate("SindenLightgun", english);
	}
	static void Send(unsigned player, const QJsonObject& command)
	{
		auto* process = hosts[player].process;
		if (process && process->state() == QProcess::Running)
			process->write(QJsonDocument(command).toJson(QJsonDocument::Compact) + '\n');
	}

	static bool UpdateHardwareOwnership()
	{
#ifdef _WIN32
		const VMState vm_state = VMManager::GetState();
		const bool playing = vm_state >= VMState::Initializing && vm_state <= VMState::Resetting;
		if (playing && !game_marker)
		{
			game_marker = CreateEventW(nullptr, TRUE, FALSE, GAME_MARKER_NAME);
			if (instance_marker)
				SetEvent(instance_marker);
		}
		else if (!playing && game_marker)
		{
			CloseHandle(game_marker);
			game_marker = nullptr;
			if (instance_marker)
				ResetEvent(instance_marker);
		}

		const bool yield_hardware = OtherInstanceHasPriority(playing);
		if (owns_hardware && yield_hardware && !release_deadline)
		{
			// An open game outranks a game list. Between two games, the foreground wins.
			release_deadline = QDateTime::currentMSecsSinceEpoch() + 4000;
			for (unsigned player = 0; player < hosts.size(); player++)
			{
				Send(player, {{"command", "stop"}});
				hosts[player].process->closeWriteChannel();
			}
		}

		if (release_deadline)
		{
			bool stopped = true;
			for (auto& host : hosts)
			{
				if (host.process->state() == QProcess::NotRunning)
				{
					host.restart_after = 0;
					continue;
				}
				stopped = false;
				if (QDateTime::currentMSecsSinceEpoch() >= release_deadline)
					host.process->kill();
			}
			if (!stopped)
				return false;

			ReleaseMutex(hardware_mutex);
			owns_hardware = false;
			release_deadline = 0;
		}

		if (yield_hardware || !hardware_mutex)
			return false;
		if (!owns_hardware)
		{
			const DWORD result = WaitForSingleObject(hardware_mutex, 0);
			owns_hardware = result == WAIT_OBJECT_0 || result == WAIT_ABANDONED;
		}
		return owns_hardware;
#else
		return false;
#endif
	}

	static void Start(unsigned player)
	{
		auto& host = hosts[player];
		if (closing || !host.process || host.process->state() != QProcess::NotRunning || QDateTime::currentMSecsSinceEpoch() < host.restart_after)
			return;
		QString helper = QDir(QCoreApplication::applicationDirPath()).filePath("lightgun/SindenLightgunHost.exe");
		if (!QFileInfo::exists(helper))
			return;
		host.configuration.clear();
		host.incoming.clear();
		host.state = {{"connected", false}, {"preparing", true}};
		host.process->setProgram(helper);
		host.process->setArguments({"--pcsx2-host", QString::number(QCoreApplication::applicationPid()), QString::number(player)});
		host.process->setWorkingDirectory(QFileInfo(helper).absolutePath());
		host.process->start();
	}
	void Refresh()
	{
		if (closing || !UpdateHardwareOwnership())
			return;

		std::array<QJsonObject, 2> configs;
		{
			auto lock = Host::GetSettingsLock();
			SettingsInterface* si = Host::Internal::GetInputSettingsLayer();
			if (!si)
				si = Host::Internal::GetBaseSettingsLayer();
			for (unsigned player = 0; player < 2; player++)
			{
				auto& config = configs[player];
				const char* section = Pad::SindenSection(player);
				const Pad::SindenMode mode = Pad::GetSindenMode(*si, player);
				const bool gun = mode == Pad::SindenMode::GunCon2;
				config["command"] = "configure";
				config["mode"] = gun ? "GunCon2" : "HyperBlaster";
				config["enabled"] = mode != Pad::SindenMode::None;
				config["settingsActive"] = settings_player >= 0;
				QJsonArray masks, bindings;
				for (unsigned i = 0; i < Pad::SindenMasks.size(); i++)
				{
					masks.append(static_cast<qint64>(Pad::SindenMasks[i]));
					unsigned action = si->GetUIntValue(section, QString(gun ? "GunConButton%1" : "HyperButton%1").arg(i).toUtf8().constData(), gun ? Pad::SindenGunDefaults[i] : Pad::SindenHyperDefaults[i]);
					if (gun && (action == (1u << 17) || action == (1u << 18)))
						action = Pad::SindenGunDefaults[i];
					bindings.append(static_cast<qint64>(action));
				}
				config["masks"] = masks;
				config["bindings"] = bindings;
			}
		}
		for (unsigned player = 0; player < 2; player++)
		{
			auto& host = hosts[player];
			auto& config = configs[player];
			config["settingsFile"] = QDir(QString::fromStdString(EmuFolders::Settings)).filePath("PCSX2.ini");
			config["language"] = QString::fromStdString(Host::GetBaseStringSettingValue("UI", "Language", ""));
			config["viewport"] = static_cast<qint64>(g_main_window ? g_main_window->sindenRenderWindowId() : 0);
			QScreen* screen = g_main_window ? g_main_window->screen() : QGuiApplication::primaryScreen();
			if (screen)
				config["monitor"] = screen->name();
			if (player == 0 || config["enabled"].toBool() || settings_player == 1)
				Start(player);
			const QByteArray json = QJsonDocument(config).toJson(QJsonDocument::Compact);
			if (host.process && host.process->state() == QProcess::Running && json != host.configuration)
			{
				Send(player, config);
				host.configuration = json;
			}
		}
	}
	void Initialize()
	{
#ifdef _WIN32
		if (refresh_timer)
			return;
		closing = false;
		instance_marker = CreateEventW(nullptr, TRUE, FALSE, InstanceName(GetCurrentProcessId()).c_str());
		hardware_mutex = CreateMutexW(nullptr, FALSE, L"Local\\PCSX2.SindenLightgun.Hardware");
		MigrateButtonDefaults();
		for (unsigned player = 0; player < 2; player++)
		{
			auto& host = hosts[player];
			host.process = new QProcess(qApp);
			QObject::connect(host.process, &QProcess::started, qApp, [] { Refresh(); });
			QObject::connect(host.process, &QProcess::readyReadStandardOutput, qApp, [player] {
				auto& host = hosts[player];
				host.incoming += host.process->readAllStandardOutput();
				while (true)
				{
					const qsizetype newline = host.incoming.indexOf('\n');
					if (newline < 0)
						break;
					const auto document = QJsonDocument::fromJson(host.incoming.left(newline));
					host.incoming.remove(0, newline + 1);
					if (document.isObject() && document.object()["type"] == "status")
						host.state = document.object();
				}
				if (host.incoming.size() > 65536)
					host.incoming.clear();
			});
			QObject::connect(host.process, &QProcess::readyReadStandardError, qApp, [player] { hosts[player].process->readAllStandardError(); });
			QObject::connect(host.process, &QProcess::finished, qApp, [player](int, QProcess::ExitStatus) {
				hosts[player].state = {{"connected", false}};
				hosts[player].restart_after = QDateTime::currentMSecsSinceEpoch() + 3000;
			});
		}
		refresh_timer = new QTimer(qApp);
		refresh_timer->setInterval(250);
		QObject::connect(refresh_timer, &QTimer::timeout, qApp, [] { Refresh(); });
		refresh_timer->start();
		Refresh();
#endif
	}
	void Shutdown()
	{
		closing = true;
		if (refresh_timer)
			refresh_timer->stop();
		for (unsigned player = 0; player < 2; player++)
		{
			auto* process = hosts[player].process;
			if (!process)
				continue;
			Send(player, {{"command", "stop"}});
			process->closeWriteChannel();
			if (process->state() != QProcess::NotRunning && !process->waitForFinished(3000))
			{
				process->terminate();
				if (!process->waitForFinished(1000))
				{
					process->kill();
					process->waitForFinished(1000);
				}
			}
		}
#ifdef _WIN32
		if (owns_hardware)
			ReleaseMutex(hardware_mutex);
		if (hardware_mutex)
			CloseHandle(hardware_mutex);
		if (game_marker)
			CloseHandle(game_marker);
		if (instance_marker)
			CloseHandle(instance_marker);
#endif
	}
	void SetSettingsActive(bool active, unsigned player)
	{
		settings_player = active ? static_cast<int>(player) : -1;
		Refresh();
	}
	void CameraCheck(unsigned player) { Send(player, {{"command", "camera"}}); }
	void Reconnect(unsigned player)
	{
		if (closing || !UpdateHardwareOwnership())
			return;
		Start(player);
		Send(player, {{"command", "reconnect"}});
	}
	QJsonObject Status(unsigned player) { return player < hosts.size() ? hosts[player].state : QJsonObject{}; }
} // namespace SindenLightgun
