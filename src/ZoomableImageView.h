#pragma once

#include <QScrollArea>
#include <opencv2/core.hpp>

class QLabel;

class ZoomableImageView : public QScrollArea {
    Q_OBJECT

public:
    explicit ZoomableImageView(QWidget* parent = nullptr);

    void setImageBgr(const cv::Mat& imageBgr);
    void resetZoom();
    void zoomBy(double factor);

protected:
    void wheelEvent(QWheelEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void updateDisplay();
    void fitToViewport();
    void updateDragCursor();

    QLabel* imageLabel_ = nullptr;
    QPixmap sourcePixmap_;
    double zoomFactor_ = 1.0;
    bool userZoomed_ = false;
    bool dragging_ = false;
    QPoint lastDragGlobalPos_;
};
