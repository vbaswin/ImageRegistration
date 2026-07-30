#pragma once
#include <QElapsedTimer>
#include <QSlider>

// A QSlider that maps drag distance to value through a speed-dependent gain:
// inch the handle along and every pixel is worth a fraction of a step, throw it
// and every pixel is worth several. The leftover fraction is carried between
// move events, so a slow drag is not rounded away to nothing.
class PrecisionSlider : public QSlider
{
    Q_OBJECT

public:
    explicit PrecisionSlider(Qt::Orientation orientation,
                             QWidget *parent = nullptr);

    // Value units per pixel at the slow and fast ends of a drag.
    void setDragGain(double slowGain, double fastGain);

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    bool handleContains(const QPoint &pos) const;
    int axisPos(const QPoint &pos) const;

    double m_slowGain = 0.15;
    double m_fastGain = 6.0;

    bool m_dragging = false;
    int m_lastPos = 0;
    double m_carry = 0.0;
    QElapsedTimer m_moveClock;
};
