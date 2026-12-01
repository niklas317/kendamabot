// Minimal live plot of commanded vs. measured joint position (no external deps).
#pragma once

#include <QWidget>

#include <deque>
#include <utility>

namespace piper_rviz_plugins
{

class ResponsePlot : public QWidget
{
  Q_OBJECT

public:
  explicit ResponsePlot(QWidget * parent = nullptr);

  using Series = std::deque<std::pair<double, double>>;  // (time [s], value [deg])

  /// Replace the data; `now` is the right edge of the time axis.
  void setData(
    const Series & measured, const Series & commanded, double now,
    const QString & title);

  QSize sizeHint() const override {return {360, 180};}

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  Series measured_, commanded_;
  double now_{0.0};
  double window_s_{8.0};
  QString title_;
};

}  // namespace piper_rviz_plugins
