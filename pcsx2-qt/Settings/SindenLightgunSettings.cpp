// SPDX-License-Identifier: GPL-3.0+
// The page writes the same native input profile as the other
// controller pages. The helper only acquires input and performs camera tracking.
#include "SindenLightgun.h"
#include "ControllerSettingsWindow.h"
#include "SindenDiagram.h"
#include "QtHost.h"
#include "pcsx2/Host.h"
#include "common/SettingsInterface.h"
#include "pcsx2/SIO/Pad/SindenMode.h"
#include <QtCore/QTimer>
#include <QtCore/QDateTime>
#include <QtCore/QDir>
#include <QtCore/QTranslator>
#include <QtGui/QPainter>
#include <QtGui/QPainterPath>
#include <QtGui/QShowEvent>
#include <QtWidgets/QComboBox>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QLabel>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QScrollArea>
#include <QtWidgets/QStyleOptionComboBox>
#include <QtWidgets/QVBoxLayout>
#include <algorithm>
#include <array>

namespace SindenLightgun
{
	constexpr auto default_masks = Pad::SindenMasks;
	constexpr auto gun_defaults = Pad::SindenGunDefaults;
	constexpr auto hyper_defaults = Pad::SindenHyperDefaults;
	constexpr int button_count = static_cast<int>(default_masks.size());
	struct ComboText
	{
		const char* context;
		const char* source;
		const char* suffix = nullptr;
	};

	static int LongestItemWidth(QComboBox* box, std::initializer_list<ComboText> items)
	{
		const QFontMetrics metrics(box->font());
		int width = 0;
		auto measure = [&](const QString& text) { width = std::max(width, metrics.horizontalAdvance(text)); };
		auto measure_translations = [&](const QTranslator* translator) {
			for (const auto& item : items)
			{
				auto translated = [&](const char* source) {
					const QString text = translator ? translator->translate(item.context, source) : QCoreApplication::translate(item.context, source);
					return text.isEmpty() ? QString::fromUtf8(source) : text;
				};
				QString text = translated(item.source);
				if (item.suffix)
					text += " (" + translated(item.suffix) + ")";
				measure(text);
			}
		};
		for (const auto& item : items)
		{
			measure(QString::fromUtf8(item.source) + (item.suffix ? " (" + QString::fromUtf8(item.suffix) + ")" : QString()));
		}
		measure_translations(nullptr);
		const QDir directory(QCoreApplication::applicationDirPath() + "/translations");
		for (const QString& file : directory.entryList({"pcsx2-qt_*.qm"}, QDir::Files))
		{
			QTranslator translator;
			if (translator.load(directory.filePath(file)))
				measure_translations(&translator);
		}
		QStyleOptionComboBox option;
		option.initFrom(box);
		return box->style()->sizeFromContents(QStyle::CT_ComboBox, &option, QSize(width + 4, metrics.height()), box).width();
	}

	class Page final : public QWidget
	{
		ControllerSettingsWindow* window;
		const unsigned player;
		const char* section;
		QComboBox* mode;
		QLabel* status;
		QLabel* hint;
		QPushButton* camera;
		Diagram* diagram;
		std::array<QComboBox*, button_count> actions{};
		std::array<QLabel*, button_count> indicators{};
		qint64 last_sequence = -1;
		std::array<qint64, button_count> light_until{};
		bool loading = true;

	public:
		Page(QWidget* parent, ControllerSettingsWindow* owner, unsigned player_index)
			: QWidget(parent)
			, window(owner)
			, player(player_index)
			, section(Pad::SindenSection(player_index))
		{
			auto* outer = new QVBoxLayout(this);
			auto* scroll = new QScrollArea(this);
			scroll->setWidgetResizable(true);
			scroll->setFrameShape(QFrame::NoFrame);
			auto* content = new QWidget(scroll);
			scroll->setWidget(content);
			outer->addWidget(scroll);
			auto* layout = new QVBoxLayout(content);
			auto* title = new QLabel(QStringLiteral("Sinden Lightgun %1").arg(player + 1), this);
			QFont font = title->font();
			font.setPointSize(font.pointSize() + 4);
			font.setBold(true);
			title->setFont(font);
			layout->addWidget(title);
			status = new QLabel(this);
			layout->addWidget(status);
			auto* type_row = new QHBoxLayout();
			type_row->addWidget(new QLabel(Text("Emulated device"), this));
			mode = new QComboBox(this);
			mode->addItem(Text("GunCon 2"), "GunCon2");
			mode->addItem(Text("Hyper Blaster") + " (" + Text("Police 24/7") + ")", "HyperBlaster");
			mode->addItem(QCoreApplication::translate("Pad", "Not Connected"), "None");
			const std::string selected = window->getBoolValue(section, "Enabled", true) ? window->getStringValue(section, "Mode", "None") : "None";
			const int selected_index = mode->findData(QString::fromStdString(selected));
			mode->setCurrentIndex(selected_index >= 0 ? selected_index : mode->findData("None"));
			mode->setFixedWidth(LongestItemWidth(mode, {
				{"SindenLightgun", "GunCon 2"},
				{"SindenLightgun", "Hyper Blaster", "Police 24/7"},
				{"Pad", "Not Connected"}}));
			type_row->addWidget(mode);
			type_row->addStretch();
			layout->addLayout(type_row);
			diagram = new Diagram(this);
			diagram->setMaximumWidth(900);
			layout->addWidget(diagram);
			hint = new QLabel(this);
			hint->setWordWrap(true);
			layout->addWidget(hint);
			auto* grid = new QGridLayout();
			grid->addWidget(new QLabel(Text("Input"), this), 0, 0);
			grid->addWidget(new QLabel(Text("Button assignment"), this), 0, 2);
			grid->addWidget(new QLabel(Text("Input"), this), 0, 4);
			grid->addWidget(new QLabel(Text("Button assignment"), this), 0, 6);
			const char* en[] = {"1 Left front", "2 Left rear", "3 Right front", "4 Right rear", "5 Pump-action slide"};
			const char* dpad[] = {"D-Pad Up", "D-Pad Right", "D-Pad Down", "D-Pad Left"};
			for (int i = 0; i < button_count; i++)
			{
				const bool trigger = i == static_cast<int>(Pad::SindenTriggerIndex);
				const int row = trigger ? 1 : i < 5 ? i + 2 : i - 4;
				const int column = trigger || i < 5 ? 0 : 4;
				const QString label = trigger ? QCoreApplication::translate("USB", "Trigger") : i < 5 ? Text(en[i]) : QCoreApplication::translate("USB", dpad[i - 5]);
				grid->addWidget(new QLabel(label, this), row, column);
				indicators[i] = new QLabel(this);
				indicators[i]->setFixedWidth(20);
				grid->addWidget(indicators[i], row, column + 1);
				actions[i] = new QComboBox(this);
				grid->addWidget(actions[i], row, column + 2);
				QObject::connect(actions[i], &QComboBox::currentIndexChanged, this, [this] { Save(); });
			}
			grid->setColumnMinimumWidth(3, 24);
			grid->setColumnStretch(7, 1);
			layout->addLayout(grid);
			auto* buttons = new QHBoxLayout();
			camera = new QPushButton(Text("Aim Setup"), this);
			buttons->addWidget(camera);
			auto* reconnect = new QPushButton(Text("Reconnect"), this);
			buttons->addWidget(reconnect);
			auto* reset = new QPushButton(Text("Restore defaults"), this);
			buttons->addWidget(reset);
			buttons->addStretch();
			layout->addLayout(buttons);
			layout->addStretch();
			QObject::connect(camera, &QPushButton::clicked, this, [this] { CameraCheck(player); });
			QObject::connect(reconnect, &QPushButton::clicked, this, [this] { Reconnect(player); });
			QObject::connect(reset, &QPushButton::clicked, this, [this] {loading=true;for(int i=0;i<button_count;i++)actions[i]->setCurrentIndex(actions[i]->findData(IsGunCon()?gun_defaults[i]:hyper_defaults[i]));loading=false;Save(); });
			QObject::connect(mode, &QComboBox::currentIndexChanged, this, [this] {LoadActions();Save(); });
			LoadActions();
			loading = false;
			auto* timer = new QTimer(this);
			timer->setInterval(50);
			QObject::connect(timer, &QTimer::timeout, this, [this] { UpdateStatus(); });
			timer->start();
			UpdateStatus();
		}

	protected:
		void showEvent(QShowEvent* e) override
		{
			QWidget::showEvent(e);
			SetSettingsActive(true, player);
		}
		void hideEvent(QHideEvent* e) override
		{
			QWidget::hideEvent(e);
			SetSettingsActive(false, player);
		}
		~Page() override
		{
			if (isVisible())
				SetSettingsActive(false, player);
		}

	private:
		bool IsGunCon() const { return mode->currentData().toString() == "GunCon2"; }
		bool HasDevice() const { return mode->currentData().toString() != "None"; }
		void LoadActions()
		{
			const bool previous = loading;
			loading = true;
			const bool gun = IsGunCon();
			for (int i = 0; i < button_count; i++)
			{
				auto* box = actions[i];
				box->clear();
				box->addItem(QString(), 0u);
				if (gun)
				{
					box->addItem(QCoreApplication::translate("USB", "Trigger"), 1u);
					box->addItem(QCoreApplication::translate("USB", "A"), 1u << 30);
					box->addItem(QCoreApplication::translate("USB", "B"), 1u << 29);
					box->addItem(QCoreApplication::translate("USB", "C"), 1u << 28);
					box->addItem(QCoreApplication::translate("USB", "Start"), 1u << 19);
					box->addItem(QCoreApplication::translate("USB", "Select"), 1u << 16);
					box->addItem(QCoreApplication::translate("USB", "D-Pad Up"), 1u << 20);
					box->addItem(QCoreApplication::translate("USB", "D-Pad Right"), 1u << 21);
					box->addItem(QCoreApplication::translate("USB", "D-Pad Down"), 1u << 22);
					box->addItem(QCoreApplication::translate("USB", "D-Pad Left"), 1u << 23);
				}
				else
				{
					box->addItem(QCoreApplication::translate("USB", "Trigger"), 1u);
					box->addItem(Text("Start"), 2u);
					box->addItem(Text("Special"), 4u);
					box->addItem(Text("Dodge left (Capture Eye)"), 8u);
					box->addItem(Text("Dodge right (Capture Eye)"), 16u);
					box->addItem(Text("Crouch (Capture Eye)"), 32u);
				}
				const auto key = QString(gun ? "GunConButton%1" : "HyperButton%1").arg(i).toStdString();
				const unsigned value = static_cast<unsigned>(window->getIntValue(section, key.c_str(), gun ? gun_defaults[i] : hyper_defaults[i]));
				const int index = box->findData(value);
				box->setCurrentIndex(index >= 0 ? index : box->findData(gun ? gun_defaults[i] : hyper_defaults[i]));
				box->setEnabled(HasDevice());
			}
			const int width = LongestItemWidth(actions.front(), {
				{"USB", "Trigger"}, {"USB", "A"}, {"USB", "B"}, {"USB", "C"},
				{"USB", "Start"}, {"USB", "Select"},
				{"USB", "D-Pad Up"}, {"USB", "D-Pad Right"},
				{"USB", "D-Pad Down"}, {"USB", "D-Pad Left"},
				{"SindenLightgun", "Start"}, {"SindenLightgun", "Special"},
				{"SindenLightgun", "Dodge left (Capture Eye)"},
				{"SindenLightgun", "Dodge right (Capture Eye)"},
				{"SindenLightgun", "Crouch (Capture Eye)"}});
			for (auto* box : actions)
				box->setFixedWidth(width);
			hint->setText(!HasDevice() ? Text("Choose an emulated device.") : gun ? Text("Assign the trigger, side buttons, slide and D-pad below.") :
				Text("Assign Trigger, Start, Special or Capture Eye actions to each input."));
			loading = previous;
		}
		void Save()
		{
			if (loading)
				return;
			const bool profile = window->isEditingProfile();
			{
				auto lock = Host::GetSettingsLock();
				SettingsInterface* si = profile ? window->getProfileSettingsInterface() : Host::Internal::GetBaseSettingsLayer();
				si->DeleteValue(section, "Enabled");
				si->SetStringValue(section, "Mode", mode->currentData().toString().toUtf8().constData());
				si->DeleteValue(section, "Source");
				for (int i = 0; i < button_count; i++)
				{
					si->SetUIntValue(section, QString("Mask%1").arg(i).toUtf8().constData(), default_masks[i]);
					if (HasDevice())
						si->SetUIntValue(section, QString(IsGunCon() ? "GunConButton%1" : "HyperButton%1").arg(i).toUtf8().constData(), actions[i]->currentData().toUInt());
				}
			}
			if (profile)
				window->saveAndReloadGameSettings();
			else
			{
				Host::CommitBaseSettingChanges();
				g_emu_thread->applySettings();
			}
			Refresh();
		}
		void UpdateStatus()
		{
			const auto current = Status(player);
			const bool connected = current["connected"].toBool(), ready = current["cameraReady"].toBool();
			const QString device = QStringLiteral("Sinden Lightgun %1").arg(player + 1);
			status->setText(QStringLiteral("%1 %2 %3").arg(connected ? "●" : "○", device, connected ? Text("Connected") : current["preparing"].toBool() ? Text("Connecting…") :
																																													  Text("Disconnected")));
			status->setToolTip(current["message"].toString());
			camera->setEnabled(ready && !current["checking"].toBool());
			const unsigned word = current["rawButtons"].toInteger();
			const qint64 sequence = current["sequence"].toInteger();
			const unsigned pulses = sequence != last_sequence ? static_cast<unsigned>(current["pressedButtons"].toInteger()) : 0;
			last_sequence = sequence;
			unsigned pressed = 0;
			const qint64 now = QDateTime::currentMSecsSinceEpoch();
			for (int i = 0; i < button_count; i++)
			{
				if (pulses & default_masks[i])
					light_until[i] = now + 180;
				const bool down = connected && ((word & default_masks[i]) || now < light_until[i] ||
					(i == static_cast<int>(Pad::SindenTriggerIndex) && current["trigger"].toBool()));
				if (down)
					pressed |= 1u << i;
				indicators[i]->setText(down ? "●" : "○");
				indicators[i]->setStyleSheet(down ? "color:#259b49;" : "");
			}
			if (diagram->pressed != pressed)
			{
				diagram->pressed = pressed;
				diagram->update();
			}
		}
	};
	QWidget* CreateSettingsPage(QWidget* parent, ControllerSettingsWindow* window, unsigned player)
	{
		return new Page(parent, window, player);
	}
} // namespace SindenLightgun
