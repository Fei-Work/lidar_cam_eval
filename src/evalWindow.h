#pragma once

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFutureWatcher>
#include <QGridLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QRadioButton>
#include <QSpinBox>
#include <opencv2/core.hpp>
#include <vector>

#include "Types.h"

class QScrollArea;

class ZoomableImageView;

class CalibrationWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit CalibrationWindow(CameraConfig config, QWidget* parent = nullptr);

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
    void chooseSingleImage();
    void chooseSinglePointCloud();
    void chooseImageDirectory();
    void choosePointCloudDirectory();
    void previousFrame();
    void nextFrame();
    void requestProjection();
    void finishProjection();
    void saveExtrinsics();
    void onProjectionModeChanged();
    void onFramesPerViewChanged();
    void zoomIn();
    void zoomOut();
    void resetZoom();
    void coarseAdjustMinus();
    void coarseAdjustPlus();

private:
    void buildUi();
    void setExtrinsics(const Extrinsics& extrinsics);
    Extrinsics currentExtrinsics() const;
    ProjectionMode currentProjectionMode() const;
    void updateModeControls();
    void tryLoadSingleFrame();
    void tryLoadFramePairs(bool interactive = true);
    void loadCurrentView();
    void loadFrame(const QString& imagePath, const QString& pointCloudPath);
    void updateFrameLabel();
    void startProjection();
    void showProjections(const std::vector<cv::Mat>& images);
    void rebuildGridViews(const std::vector<cv::Mat>& images);
    std::vector<FramePair> framesForCurrentView() const;
    ZoomableImageView* currentImageView() const;
    void adjustFocusedExtrinsic(int direction);
    void updateExtrinsicStepHint(QDoubleSpinBox* spinBox);

    CameraConfig config_;
    QWidget* imageAreaWidget_ = nullptr;
    ZoomableImageView* singleImageView_ = nullptr;
    QScrollArea* gridScrollArea_ = nullptr;
    QWidget* gridWidget_ = nullptr;
    QGridLayout* gridLayout_ = nullptr;
    std::vector<ZoomableImageView*> gridViews_;
    ZoomableImageView* activeImageView_ = nullptr;
    QLabel* frameLabel_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QComboBox* projectionModeCombo_ = nullptr;
    QSpinBox* framesPerViewSpin_ = nullptr;
    QPushButton* loadImageButton_ = nullptr;
    QPushButton* loadPointCloudButton_ = nullptr;
    QPushButton* loadImageDirButton_ = nullptr;
    QPushButton* loadPointCloudDirButton_ = nullptr;
    QPushButton* previousFrameButton_ = nullptr;
    QPushButton* nextFrameButton_ = nullptr;
    QRadioButton* matrixRadio_ = nullptr;
    QRadioButton* eulerRadio_ = nullptr;
    QDoubleSpinBox* yawSpin_ = nullptr;
    QDoubleSpinBox* pitchSpin_ = nullptr;
    QDoubleSpinBox* rollSpin_ = nullptr;
    QDoubleSpinBox* xSpin_ = nullptr;
    QDoubleSpinBox* ySpin_ = nullptr;
    QDoubleSpinBox* zSpin_ = nullptr;
    QLabel* extrinsicStepHintLabel_ = nullptr;
    QPushButton* coarseMinusButton_ = nullptr;
    QPushButton* coarsePlusButton_ = nullptr;
    QDoubleSpinBox* focusedExtrinsicSpin_ = nullptr;

    QString singleImagePath_;
    QString singlePointCloudPath_;
    QString imageDirectory_;
    QString pointCloudDirectory_;
    std::vector<FramePair> frames_;
    int currentFrameIndex_ = -1;
    size_t loadedPointCount_ = 0;

    QFutureWatcher<std::vector<cv::Mat>> projectionWatcher_;
    bool projectionDirty_ = false;
};
