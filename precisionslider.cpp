#include "precisionslider.h"

#include <QMouseEvent>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QWheelEvent>

namespace {
// Drag speed, in pixels per millisecond, at which the gain reaches its fast
// end. A deliberate drag stays well under this; a flick blows past it.
constexpr double kFastDragSpeed = 1.5;
}  // namespace

PrecisionSlider::PrecisionSlider(Qt::Orientation orientation, QWidget *parent)
    : QSlider(orientation, parent)
{
    setSingleStep(1);
    setPageStep(10);
}

void PrecisionSlider::setDragGain(double slowGain, double fastGain)
{
    m_slowGain = slowGain;
    m_fastGain = fastGain;
}

int PrecisionSlider::axisPos(const QPoint &pos) const
{
    return orientation() == Qt::Horizontal ? pos.x() : pos.y();
}

bool PrecisionSlider::handleContains(const QPoint &pos) const
{
    QStyleOptionSlider opt;
    initStyleOption(&opt);

    const QRect handle = style()->subControlRect(QStyle::CC_Slider, &opt,
                                                 QStyle::SC_SliderHandle, this);
    return handle.contains(pos);
}

void PrecisionSlider::mousePressEvent(QMouseEvent *event)
{
    // Only a grab on the handle gets the custom treatment - clicking the
    // groove keeps the usual page-step jump.
    if (event->button() == Qt::LeftButton && handleContains(event->pos())) {
        m_dragging = true;
        m_lastPos = axisPos(event->pos());
        m_carry = 0.0;
        m_moveClock.start();
        setSliderDown(true);
        event->accept();
        return;
    }

    QSlider::mousePressEvent(event);
}

void PrecisionSlider::mouseMoveEvent(QMouseEvent *event)
{
    if (!m_dragging) {
        QSlider::mouseMoveEvent(event);
        return;
    }

    const int pos = axisPos(event->pos());
    const int deltaPx = pos - m_lastPos;
    m_lastPos = pos;

    if (deltaPx == 0) {
        event->accept();
        return;
    }

    // restart() is the gap since the previous move event. Floor it at 1ms so a
    // burst of same-millisecond events cannot divide by zero.
    const qint64 elapsedMs = qMax<qint64>(1, m_moveClock.restart());
    const double speed = qAbs(deltaPx) / static_cast<double>(elapsedMs);
    const double blend = qBound(0.0, speed / kFastDragSpeed, 1.0);
    const double gain = m_slowGain + blend * (m_fastGain - m_slowGain);

    // A vertical slider counts upwards while y grows downwards.
    const double direction = orientation() == Qt::Horizontal ? 1.0 : -1.0;
    m_carry += deltaPx * gain * direction;

    // Whole steps go to the value and the remainder waits for the next event.
    // That carry is what lets a one-pixel nudge be worth less than one step.
    const int whole = static_cast<int>(m_carry);
    if (whole != 0) {
        m_carry -= whole;
        setValue(value() + whole);
    }

    event->accept();
}

void PrecisionSlider::mouseReleaseEvent(QMouseEvent *event)
{
    if (m_dragging) {
        m_dragging = false;
        m_carry = 0.0;
        setSliderDown(false);
        event->accept();
        return;
    }

    QSlider::mouseReleaseEvent(event);
}

void PrecisionSlider::wheelEvent(QWheelEvent *event)
{
    // One notch, one step. Qt's default multiplies by the desktop scroll-lines
    // setting, which is too coarse to trim a value with.
    const int notches = event->angleDelta().y() / 120;
    if (notches == 0) {
        QSlider::wheelEvent(event);
        return;
    }

    setValue(value() + notches * singleStep());
    event->accept();
}
