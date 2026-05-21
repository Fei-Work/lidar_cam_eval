#include "ZoomableImageView.h"

#include <QImage>
#include <QLabel>
#include <QMouseEvent>
#include <QPixmap>
#include <QResizeEvent>
#include <QScrollBar>
#include <QWheelEvent>
#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace {

QPixmap matToPixmap(const cv::Mat& imageBgr)
{
    if (imageBgr.empty()) {
        return {};
    }

    cv::Mat imageRgb;
    cv::cvtColor(imageBgr, imageRgb, cv::COLOR_BGR2RGB);
    const QImage image(
        imageRgb.data,
        imageRgb.cols,
        imageRgb.rows,
        static_cast<int>(imageRgb.step),
        QImage::Format_RGB888);
    return QPixmap::fromImage(image.copy());
}

}  // namespace

ZoomableImageView::ZoomableImageView(QWidget* parent)
    : QScrollArea(parent)
{
    imageLabel_ = new QLabel;
    imageLabel_->setAlignment(Qt::AlignCenter);
    imageLabel_->setStyleSheet("background-color: #2e2e2e; color: white;");
    imageLabel_->setMouseTracking(true);
    setWidget(imageLabel_);
    setWidgetResizable(false);
    setBackgroundRole(QPalette::Dark);
    viewport()->installEventFilter(this);
    imageLabel_->installEventFilter(this);
}

void ZoomableImageView::setImageBgr(const cv::Mat& imageBgr)
{
    dragging_ = false;
    sourcePixmap_ = matToPixmap(imageBgr);
    userZoomed_ = false;
    fitToViewport();
}

void ZoomableImageView::resetZoom()
{
    dragging_ = false;
    userZoomed_ = false;
    fitToViewport();
}

void ZoomableImageView::zoomBy(double factor)
{
    if (sourcePixmap_.isNull()) {
        return;
    }
    userZoomed_ = true;
    zoomFactor_ = std::clamp(zoomFactor_ * factor, 0.05, 10.0);
    updateDisplay();
}

void ZoomableImageView::wheelEvent(QWheelEvent* event)
{
    const int delta = event->angleDelta().y();
    if (delta > 0) {
        zoomBy(1.15);
    } else if (delta < 0) {
        zoomBy(1.0 / 1.15);
    }
    event->accept();
}

void ZoomableImageView::resizeEvent(QResizeEvent* event)
{
    QScrollArea::resizeEvent(event);
    if (!userZoomed_) {
        fitToViewport();
    }
}

bool ZoomableImageView::eventFilter(QObject* watched, QEvent* event)
{
    Q_UNUSED(watched);

    if (sourcePixmap_.isNull()) {
        return QScrollArea::eventFilter(watched, event);
    }

    switch (event->type()) {
    case QEvent::MouseButtonPress: {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton) {
            dragging_ = true;
            lastDragGlobalPos_ = mouseEvent->globalPos();
            setCursor(Qt::ClosedHandCursor);
            return true;
        }
        break;
    }
    case QEvent::MouseMove:
        if (dragging_) {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            const QPoint delta = mouseEvent->globalPos() - lastDragGlobalPos_;
            lastDragGlobalPos_ = mouseEvent->globalPos();
            horizontalScrollBar()->setValue(horizontalScrollBar()->value() - delta.x());
            verticalScrollBar()->setValue(verticalScrollBar()->value() - delta.y());
            return true;
        }
        updateDragCursor();
        break;
    case QEvent::MouseButtonRelease: {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton && dragging_) {
            dragging_ = false;
            updateDragCursor();
            return true;
        }
        break;
    }
    default:
        break;
    }

    return QScrollArea::eventFilter(watched, event);
}

void ZoomableImageView::updateDragCursor()
{
    if (sourcePixmap_.isNull()) {
        unsetCursor();
        return;
    }
    setCursor(Qt::OpenHandCursor);
}

void ZoomableImageView::fitToViewport()
{
    if (sourcePixmap_.isNull()) {
        imageLabel_->clear();
        imageLabel_->setText("请选择图像和 PCD");
        imageLabel_->resize(viewport()->size());
        unsetCursor();
        return;
    }

    const double fitWidth = static_cast<double>(viewport()->width()) / sourcePixmap_.width();
    const double fitHeight = static_cast<double>(viewport()->height()) / sourcePixmap_.height();
    zoomFactor_ = std::clamp(std::min(fitWidth, fitHeight), 0.05, 10.0);
    updateDisplay();
}

void ZoomableImageView::updateDisplay()
{
    if (sourcePixmap_.isNull()) {
        return;
    }

    const int width = std::max(1, static_cast<int>(sourcePixmap_.width() * zoomFactor_));
    const int height = std::max(1, static_cast<int>(sourcePixmap_.height() * zoomFactor_));
    imageLabel_->setPixmap(sourcePixmap_.scaled(width, height, Qt::KeepAspectRatio, Qt::SmoothTransformation));
    imageLabel_->resize(width, height);
    updateDragCursor();
}
