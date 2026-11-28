#include "response_plot.hpp"

#include <QPainter>
#include <QFontMetrics>
#include <QPainterPath>

#include <algorithm>
#include <cmath>
#include <limits>

namespace piper_rviz_plugins
{

ResponsePlot::ResponsePlot(QWidget * parent)
: QWidget(parent)
{
  setMinimumHeight(140);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void ResponsePlot::setData(
  const Series & measured, const Series & commanded, double now,
  const QString & title)
{
  measured_ = measured;
  commanded_ = commanded;
  now_ = now;
  title_ = title;
  update();
}

void ResponsePlot::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  const QPalette & pal = palette();
  p.fillRect(rect(), pal.base());

  const QFontMetrics metrics(font());
  const int left = metrics.horizontalAdvance("-000.0") + 8, right = 8;
  const int top = metrics.height() + 4, bottom = metrics.height() + 4;
  const QRectF area(left, top, width() - left - right, height() - top - bottom);
  if (area.width() < 20 || area.height() < 20) {
    return;
  }
  const double t0 = now_ - window_s_;

  // y range over visible data
  double lo = std::numeric_limits<double>::infinity();
  double hi = -lo;
  for (const auto * s : {&measured_, &commanded_}) {
    for (const auto & [t, v] : *s) {
      if (t >= t0) {
        lo = std::min(lo, v);
        hi = std::max(hi, v);
      }
    }
  }
  p.setPen(pal.color(QPalette::Text));
  p.drawText(QRectF(left, 0, area.width(), top), Qt::AlignLeft | Qt::AlignVCenter, title_);
  if (!std::isfinite(lo)) {
    p.drawText(area, Qt::AlignCenter, tr("no data"));
    p.drawRect(area);
    return;
  }
  const double span = std::max(hi - lo, 0.5);  // at least 0.5 deg
  const double mid = 0.5 * (hi + lo);
  lo = mid - 0.6 * span;
  hi = mid + 0.6 * span;

  auto map = [&](double t, double v) {
      return QPointF(area.left() + (t - t0) / window_s_ * area.width(),
               area.bottom() - (v - lo) / (hi - lo) * area.height());
    };

  // grid + labels
  QColor grid = pal.color(QPalette::Mid);
  grid.setAlpha(90);
  for (int i = 0; i <= 4; ++i) {
    const double v = lo + (hi - lo) * i / 4.0;
    const QPointF a = map(t0, v);
    p.setPen(grid);
    p.drawLine(QPointF(area.left(), a.y()), QPointF(area.right(), a.y()));
    p.setPen(pal.color(QPalette::Text));
    p.drawText(QRectF(0, a.y() - 8, left - 4, 16), Qt::AlignRight | Qt::AlignVCenter,
      QString::number(v, 'f', 1));
  }
  for (int s = 0; s <= static_cast<int>(window_s_); s += 2) {
    const double t = t0 + s;
    const QPointF a = map(t, lo);
    p.setPen(grid);
    p.drawLine(QPointF(a.x(), area.top()), QPointF(a.x(), area.bottom()));
    p.setPen(pal.color(QPalette::Text));
    p.drawText(QRectF(a.x() - 30, area.bottom() + 2, 60, bottom - 2), Qt::AlignCenter,
      QString("%1s").arg(s - static_cast<int>(window_s_)));
  }
  p.setPen(pal.color(QPalette::Mid));
  p.drawRect(area);

  auto draw = [&](const Series & s, const QColor & c, bool stairs) {
      QPainterPath path;
      bool first = true;
      double last_v = 0.0;
      for (const auto & [t, v] : s) {
        if (t < t0) {
          last_v = v;
          continue;
        }
        if (first) {
          path.moveTo(map(std::max(t0, t), v));
          first = false;
        } else {
          if (stairs) {
            path.lineTo(map(t, last_v));
          }
          path.lineTo(map(t, v));
        }
        last_v = v;
      }
      if (!first && stairs) {
        path.lineTo(map(now_, last_v));
      }
      p.setPen(QPen(c, stairs ? 1.5 : 2.0, stairs ? Qt::DashLine : Qt::SolidLine));
      p.setClipRect(area);
      p.drawPath(path);
      p.setClipping(false);
    };
  draw(commanded_, QColor(230, 120, 30), true);
  draw(measured_, QColor(40, 120, 220), false);

  // legend (right aligned, sized from the font)
  const QFontMetrics fm(font());
  const QString l1 = tr("measured"), l2 = tr("commanded (dashed)");
  const int w2 = fm.horizontalAdvance(l2), w1 = fm.horizontalAdvance(l1), gap = 12;
  p.setPen(QColor(230, 120, 30));
  p.drawText(QRectF(area.right() - w2, 0, w2, top), Qt::AlignRight | Qt::AlignVCenter, l2);
  p.setPen(QColor(40, 120, 220));
  p.drawText(QRectF(area.right() - w2 - gap - w1, 0, w1, top),
    Qt::AlignRight | Qt::AlignVCenter, l1);
}

}  // namespace piper_rviz_plugins
