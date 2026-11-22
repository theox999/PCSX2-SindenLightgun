// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include "SindenLightgun.h"
#include <QtGui/QPainter>
#include <QtGui/QPainterPath>
#include <QtWidgets/QWidget>
#include <algorithm>

namespace SindenLightgun
{
	// Sinden side views with physical input markers.
	class Diagram final : public QWidget
	{
	public:
		unsigned pressed = 0;
		explicit Diagram(QWidget* parent)
			: QWidget(parent)
		{
			setMinimumHeight(235);
			setMaximumHeight(285);
			setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
		}

	protected:
		void paintEvent(QPaintEvent*) override
		{
			QPainter p(this);
			p.setRenderHint(QPainter::Antialiasing);
			const QColor edge(28, 36, 43), body(73, 86, 96), panel(50, 63, 73);
			for (int side = 0; side < 2; side++)
			{
				const float card = width() * .5f;
				const float scale = std::min((card - 28) / 510.f, (height() - 30) / 340.f);
				p.save();
				p.translate(side * card + (card - 510 * scale) * .5f, 26);
				p.scale(scale, scale);
				if (side)
				{
					p.translate(510, 0);
					p.scale(-1, 1);
				}
				p.translate(-18, 0);

				QPainterPath shell;
				shell.moveTo(43, 64);
				shell.lineTo(469, 64);
				shell.quadTo(482, 64, 484, 80);
				shell.lineTo(490, 126);
				shell.cubicTo(461, 134, 447, 158, 458, 184);
				shell.lineTo(514, 327);
				shell.lineTo(411, 327);
				shell.lineTo(352, 178);
				shell.quadTo(341, 156, 320, 156);
				shell.lineTo(58, 156);
				shell.quadTo(42, 156, 42, 142);
				shell.closeSubpath();
				p.setPen(QPen(edge, 2));
				p.setBrush(body);
				p.drawPath(shell);
				p.setPen(Qt::NoPen);
				p.setBrush(QColor(119, 132, 141));
				p.drawRect(QRectF(47, 67, 407, 6));

				QPainterPath grip;
				grip.moveTo(366, 178);
				grip.quadTo(378, 165, 400, 165);
				grip.cubicTo(415, 168, 421, 189, 430, 211);
				grip.lineTo(493, 309);
				grip.lineTo(426, 309);
				grip.closeSubpath();
				p.setPen(QPen(QColor(95, 109, 119), 1.5));
				p.setBrush(panel);
				p.drawPath(grip);

				QPainterPath guard;
				guard.moveTo(307, 155);
				guard.lineTo(313, 194);
				guard.quadTo(315, 213, 333, 213);
				guard.lineTo(349, 213);
				guard.quadTo(373, 213, 370, 188);
				guard.lineTo(352, 172);
				p.setBrush(Qt::NoBrush);
				p.setPen(QPen(edge, 5));
				p.drawPath(guard);
				QPainterPath trigger;
				trigger.moveTo(335, 155);
				trigger.quadTo(348, 177, 332, 196);
				p.setPen(QPen((pressed & (1u << 9)) ? QColor(35, 176, 83) : QColor(16, 24, 30), 4));
				p.drawPath(trigger);

				QPainterPath slide;
				slide.moveTo(60, 156);
				slide.lineTo(294, 156);
				slide.lineTo(294, 209);
				slide.quadTo(294, 226, 278, 226);
				slide.lineTo(76, 226);
				slide.quadTo(62, 226, 56, 214);
				slide.lineTo(49, 175);
				slide.quadTo(47, 156, 60, 156);
				slide.closeSubpath();
				p.setPen(QPen(edge, 2));
				p.setBrush((pressed & 16) ? QColor(42, 153, 83) : panel);
				p.drawPath(slide);
				p.setPen(QPen(edge, 3));
				for (int groove = 0; groove < 5; groove++)
					p.drawLine(92 + groove * 40, 194, 92 + groove * 40, 223);

				p.setBrush(edge);
				p.setPen(Qt::NoPen);
				p.drawRect(47, 54, 408, 9);
				for (int x = 57; x < 444; x += 19)
					p.drawRect(x, 48, 12, 7);
				p.drawRoundedRect(QRectF(46, 37, 15, 20), 2, 2);
				p.drawRoundedRect(QRectF(442, 29, 19, 28), 2, 2);
				p.setPen(QPen(QColor(105, 119, 129), 1));
				p.setBrush(QColor(34, 44, 52));
				for (int x = 343; x < 449; x += 16)
					p.drawRoundedRect(QRectF(x, 74, 10, 22), 2, 2);
				p.setPen(Qt::NoPen);
				for (int col = 0; col < 6; col++)
					for (int row = 0; row < 2; row++)
						p.drawEllipse(QPointF(349 + col * 18, 108 + row * 14), 3, 3);
				for (int x = 352; x < 439; x += 15)
					p.drawRect(x, 135, 4, 10);
				for (int x = 69; x < 121; x += 21)
					p.drawRoundedRect(QRectF(x, 91, 8, 26), 3, 3);

				p.setPen(QPen(edge, 1));
				p.setBrush(QColor(88, 102, 112));
				p.drawRoundedRect(QRectF(143, 90, 171, 20), 2, 2);
				p.save();
				p.translate(228, 100);
				if (side)
					p.scale(-1, 1);
				QFont brand = p.font();
				brand.setPixelSize(11);
				p.setFont(brand);
				p.setPen(edge);
				p.drawText(QRectF(-82, -10, 164, 20), Qt::AlignCenter, "SINDEN LIGHTGUN");
				p.restore();

				p.setPen(QPen(QColor(211, 91, 10), 1.5));
				p.setBrush(QColor(255, 143, 24));
				p.drawRoundedRect(QRectF(28, 77, 19, 77), 6, 6);
				p.setPen(QPen(QColor(255, 199, 81), 1));
				p.setBrush(edge);
				p.drawEllipse(QRectF(31, 86, 10, 59));

				if (!side)
				{
					p.setPen(QPen(QColor(108, 121, 131), 1));
					p.setBrush(edge);
					QPainterPath dpad;
					dpad.moveTo(262, 114);
					dpad.lineTo(272, 114);
					dpad.lineTo(272, 124);
					dpad.lineTo(282, 124);
					dpad.lineTo(282, 134);
					dpad.lineTo(272, 134);
					dpad.lineTo(272, 144);
					dpad.lineTo(262, 144);
					dpad.lineTo(262, 134);
					dpad.lineTo(252, 134);
					dpad.lineTo(252, 124);
					dpad.lineTo(262, 124);
					dpad.closeSubpath();
					p.drawPath(dpad);
					p.setPen(Qt::NoPen);
					p.setBrush(QColor(35, 176, 83));
					if (pressed & (1u << 5)) p.drawRect(QRectF(263, 115, 8, 10));
					if (pressed & (1u << 6)) p.drawRect(QRectF(272, 125, 9, 8));
					if (pressed & (1u << 7)) p.drawRect(QRectF(263, 134, 8, 9));
					if (pressed & (1u << 8)) p.drawRect(QRectF(253, 125, 9, 8));
				}
				auto marker = [&](int index, QPointF center) {
					p.setPen(QPen(QColor(221, 230, 237), 1.3));
					p.setBrush((pressed & (1u << index)) ? QColor(35, 176, 83) : QColor(58, 98, 171));
					p.drawEllipse(center, 11, 11);
					p.save();
					p.translate(center);
					if (side)
						p.scale(-1, 1);
					QFont font = p.font();
					font.setPixelSize(16);
					font.setBold(true);
					p.setFont(font);
					p.setPen(Qt::white);
					p.drawText(QRectF(-11, -11, 22, 22), Qt::AlignCenter, QString::number(index + 1));
					p.restore();
				};
				marker(side * 2, QPointF(136, 133));
				marker(side * 2 + 1, QPointF(198, 133));
				marker(4, QPointF(178, 173));
				p.restore();
				p.setPen(palette().color(QPalette::Text));
				p.drawText(QRectF(side * card, 0, card, 24), Qt::AlignCenter, Text(side ? "Right side" : "Left side"));
			}
		}
	};
} // namespace SindenLightgun
