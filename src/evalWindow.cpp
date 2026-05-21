#include "CalibrationWindow.h"

#include <QApplication>
#include <QButtonGroup>
#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFuture>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMap>
#include <QMessageBox>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWidget>
#include <QGridLayout>
#include <QScrollArea>
#include <cmath>
#include <QtConcurrent/QtConcurrent>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "PcdReader.h"
#include "Projection.h"
#include "ZoomableImageView.h"

namespace {

QStringList imageFilters()
{
    return {"*.png", "*.jpg", "*.jpeg", "*.bmp"};
}

QStringList pointCloudFilters()
{
    return {"*.pcd"};
}

QMap<QString, QString> filesByStem(const QString& directory, const QStringList& filters)
{
    QMap<QString, QString> result;
    const QDir dir(directory);
    const auto files = dir.entryInfoList(filters, QDir::Files, QDir::Name);
    for (const auto& file : files) {
        result.insert(file.completeBaseName(), file.absoluteFilePath());
    }
    return result;
}

QString projectRootPath()
{
    QDir dir(QCoreApplication::applicationDirPath());
    if (dir.dirName() == "lib" || dir.dirName() == "build") {
        dir.cdUp();
    }
    return dir.absolutePath();
}

QString resolveDataDirectory(const QString& relativePath)
{
    const QString fromApp = QDir(projectRootPath()).filePath(relativePath);
    if (QDir(fromApp).exists()) {
        return fromApp;
    }

    const QString fromCwd = QDir(QDir::currentPath()).filePath(relativePath);
    if (QDir(fromCwd).exists()) {
        return fromCwd;
    }

    return fromApp;
}

QString defaultImageDirectory()
{
    return resolveDataDirectory("data/image");
}

QString defaultPcdDirectory()
{
    return resolveDataDirectory("data/pcd");
}

QDoubleSpinBox* makeAngleSpinBox()
{
    auto* spinBox = new QDoubleSpinBox;
    spinBox->setRange(-1000.0, 1000.0);
    spinBox->setDecimals(2);
    spinBox->setSingleStep(0.1);
    spinBox->setKeyboardTracking(false);
    return spinBox;
}

QDoubleSpinBox* makeTranslationSpinBox()
{
    auto* spinBox = new QDoubleSpinBox;
    spinBox->setRange(-1000.0, 1000.0);
    spinBox->setDecimals(3);
    spinBox->setSingleStep(0.01);
    spinBox->setKeyboardTracking(false);
    return spinBox;
}

struct ProjectionJob {
    std::vector<FramePair> frames;
    Extrinsics extrinsics;
    CameraConfig config;
    ProjectionMode mode = ProjectionMode::Depth;
};

std::vector<cv::Mat> runProjectionJob(const ProjectionJob& job)
{
    std::vector<cv::Mat> projected;
    projected.reserve(job.frames.size());
    for (const auto& frame : job.frames) {
        const cv::Mat image = cv::imread(frame.imagePath.toStdString(), cv::IMREAD_COLOR);
        if (image.empty()) {
            continue;
        }
        const auto points = readPcd(frame.pointCloudPath);
        projected.push_back(renderProjection(image, points, job.extrinsics, job.config, job.mode));
    }
    return projected;
}

int gridColumnsForCount(int count)
{
    return std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
}

}  // namespace

CalibrationWindow::CalibrationWindow(CameraConfig config, QWidget* parent)
    : QMainWindow(parent), config_(std::move(config))
{
    buildUi();
    setExtrinsics(config_.defaultExtrinsics);
    connect(&projectionWatcher_, &QFutureWatcher<std::vector<cv::Mat>>::finished, this, &CalibrationWindow::finishProjection);
    imageDirectory_ = defaultImageDirectory();
    pointCloudDirectory_ = defaultPcdDirectory();
    updateModeControls();
    tryLoadFramePairs(false);
}

void CalibrationWindow::buildUi()
{
    setWindowTitle("LiDAR-Camera 外参手动标定工具 (C++ 多线程)");
    resize(1600, 820);

    auto* central = new QWidget;
    auto* mainLayout = new QHBoxLayout(central);
    setCentralWidget(central);

    auto* imageLayout = new QVBoxLayout;
    auto* zoomLayout = new QHBoxLayout;
    auto* zoomOutButton = new QPushButton("缩小");
    auto* zoomInButton = new QPushButton("放大");
    auto* resetZoomButton = new QPushButton("适应窗口");
    connect(zoomOutButton, &QPushButton::clicked, this, &CalibrationWindow::zoomOut);
    connect(zoomInButton, &QPushButton::clicked, this, &CalibrationWindow::zoomIn);
    connect(resetZoomButton, &QPushButton::clicked, this, &CalibrationWindow::resetZoom);
    zoomLayout->addWidget(zoomOutButton);
    zoomLayout->addWidget(zoomInButton);
    zoomLayout->addWidget(resetZoomButton);
    zoomLayout->addStretch();
    imageLayout->addLayout(zoomLayout);

    imageAreaWidget_ = new QWidget;
    auto* imageAreaLayout = new QVBoxLayout(imageAreaWidget_);
    imageAreaLayout->setContentsMargins(0, 0, 0, 0);

    singleImageView_ = new ZoomableImageView;
    singleImageView_->setMinimumSize(960, 640);
    singleImageView_->installEventFilter(this);
    activeImageView_ = singleImageView_;

    gridWidget_ = new QWidget;
    gridLayout_ = new QGridLayout(gridWidget_);
    gridLayout_->setContentsMargins(0, 0, 0, 0);
    gridLayout_->setSpacing(8);

    auto* gridScrollArea = new QScrollArea;
    gridScrollArea_ = gridScrollArea;
    gridScrollArea_->setWidget(gridWidget_);
    gridScrollArea_->setWidgetResizable(true);
    gridScrollArea_->setBackgroundRole(QPalette::Dark);
    gridScrollArea_->hide();

    imageAreaLayout->addWidget(singleImageView_, 1);
    imageAreaLayout->addWidget(gridScrollArea_, 1);
    imageLayout->addWidget(imageAreaWidget_, 1);
    mainLayout->addLayout(imageLayout, 4);

    auto* sideLayout = new QVBoxLayout;
    mainLayout->addLayout(sideLayout, 1);

    auto* dataGroup = new QGroupBox("数据选择");
    auto* dataLayout = new QVBoxLayout(dataGroup);
    modeCombo_ = new QComboBox;
    modeCombo_->addItems({"单张照片 + 单个 PCD", "多张照片 + 多个 PCD"});
    modeCombo_->setCurrentIndex(1);
    connect(modeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &CalibrationWindow::updateModeControls);
    dataLayout->addWidget(modeCombo_);

    loadImageButton_ = new QPushButton("选择单张照片");
    loadPointCloudButton_ = new QPushButton("选择单个 PCD");
    loadImageDirButton_ = new QPushButton("选择照片目录");
    loadPointCloudDirButton_ = new QPushButton("选择 PCD 目录");
    connect(loadImageButton_, &QPushButton::clicked, this, &CalibrationWindow::chooseSingleImage);
    connect(loadPointCloudButton_, &QPushButton::clicked, this, &CalibrationWindow::chooseSinglePointCloud);
    connect(loadImageDirButton_, &QPushButton::clicked, this, &CalibrationWindow::chooseImageDirectory);
    connect(loadPointCloudDirButton_, &QPushButton::clicked, this, &CalibrationWindow::choosePointCloudDirectory);
    dataLayout->addWidget(loadImageButton_);
    dataLayout->addWidget(loadPointCloudButton_);
    dataLayout->addWidget(loadImageDirButton_);
    dataLayout->addWidget(loadPointCloudDirButton_);

    auto* navLayout = new QHBoxLayout;
    previousFrameButton_ = new QPushButton("上一组");
    nextFrameButton_ = new QPushButton("下一组");
    connect(previousFrameButton_, &QPushButton::clicked, this, &CalibrationWindow::previousFrame);
    connect(nextFrameButton_, &QPushButton::clicked, this, &CalibrationWindow::nextFrame);
    navLayout->addWidget(previousFrameButton_);
    navLayout->addWidget(nextFrameButton_);
    dataLayout->addLayout(navLayout);

    framesPerViewSpin_ = new QSpinBox;
    framesPerViewSpin_->setRange(1, 16);
    framesPerViewSpin_->setValue(1);
    connect(framesPerViewSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &CalibrationWindow::onFramesPerViewChanged);
    dataLayout->addWidget(new QLabel("同时显示张数"));
    dataLayout->addWidget(framesPerViewSpin_);

    frameLabel_ = new QLabel("当前帧: -");
    frameLabel_->setWordWrap(true);
    dataLayout->addWidget(frameLabel_);
    sideLayout->addWidget(dataGroup);

    auto* displayGroup = new QGroupBox("投影显示");
    auto* displayLayout = new QVBoxLayout(displayGroup);
    projectionModeCombo_ = new QComboBox;
    projectionModeCombo_->addItems({"强度", "距离"});
    connect(projectionModeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &CalibrationWindow::onProjectionModeChanged);
    displayLayout->addWidget(new QLabel("投影模式"));
    displayLayout->addWidget(projectionModeCombo_);
    sideLayout->addWidget(displayGroup);

    auto* extrinsicsGroup = new QGroupBox("外参微调 (cam2lidar, ZYX)");
    auto* extrinsicsLayout = new QVBoxLayout(extrinsicsGroup);
    auto* formLayout = new QFormLayout;
    yawSpin_ = makeAngleSpinBox();
    pitchSpin_ = makeAngleSpinBox();
    rollSpin_ = makeAngleSpinBox();
    xSpin_ = makeTranslationSpinBox();
    ySpin_ = makeTranslationSpinBox();
    zSpin_ = makeTranslationSpinBox();
    formLayout->addRow("Yaw Z (deg)", yawSpin_);
    formLayout->addRow("Pitch Y (deg)", pitchSpin_);
    formLayout->addRow("Roll X (deg)", rollSpin_);
    formLayout->addRow("X (m)", xSpin_);
    formLayout->addRow("Y (m)", ySpin_);
    formLayout->addRow("Z (m)", zSpin_);
    for (auto* spinBox : {yawSpin_, pitchSpin_, rollSpin_, xSpin_, ySpin_, zSpin_}) {
        connect(spinBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &CalibrationWindow::requestProjection);
        spinBox->installEventFilter(this);
    }
    extrinsicsLayout->addLayout(formLayout);

    auto* coarseLayout = new QHBoxLayout;
    coarseMinusButton_ = new QPushButton("− ×10");
    coarsePlusButton_ = new QPushButton("+ ×10");
    connect(coarseMinusButton_, &QPushButton::clicked, this, &CalibrationWindow::coarseAdjustMinus);
    connect(coarsePlusButton_, &QPushButton::clicked, this, &CalibrationWindow::coarseAdjustPlus);
    coarseMinusButton_->installEventFilter(this);
    coarsePlusButton_->installEventFilter(this);
    coarseLayout->addWidget(coarseMinusButton_);
    coarseLayout->addWidget(coarsePlusButton_);
    extrinsicsLayout->addLayout(coarseLayout);

    extrinsicStepHintLabel_ = new QLabel("点击外参项查看微调步长");
    extrinsicStepHintLabel_->setWordWrap(true);
    extrinsicStepHintLabel_->setStyleSheet("color: #cccccc;");
    extrinsicsLayout->addWidget(extrinsicStepHintLabel_);

    sideLayout->addWidget(extrinsicsGroup);

    updateExtrinsicStepHint(yawSpin_);

    auto* saveGroup = new QGroupBox("保存外参");
    auto* saveLayout = new QVBoxLayout(saveGroup);
    auto* saveFormatGroup = new QButtonGroup(this);
    matrixRadio_ = new QRadioButton("4x4 矩阵");
    eulerRadio_ = new QRadioButton("ZYX 欧拉角 + 平移");
    matrixRadio_->setChecked(true);
    saveFormatGroup->addButton(matrixRadio_);
    saveFormatGroup->addButton(eulerRadio_);
    saveLayout->addWidget(matrixRadio_);
    saveLayout->addWidget(eulerRadio_);
    auto* saveButton = new QPushButton("保存外参");
    connect(saveButton, &QPushButton::clicked, this, &CalibrationWindow::saveExtrinsics);
    saveLayout->addWidget(saveButton);
    sideLayout->addWidget(saveGroup);
    sideLayout->addStretch();

    statusBar()->showMessage("Ready");
}

void CalibrationWindow::setExtrinsics(const Extrinsics& extrinsics)
{
    const QList<QPair<QDoubleSpinBox*, double>> values = {
        {yawSpin_, extrinsics.yawDeg},
        {pitchSpin_, extrinsics.pitchDeg},
        {rollSpin_, extrinsics.rollDeg},
        {xSpin_, extrinsics.x},
        {ySpin_, extrinsics.y},
        {zSpin_, extrinsics.z},
    };
    for (const auto& value : values) {
        value.first->blockSignals(true);
        value.first->setValue(value.second);
        value.first->blockSignals(false);
    }
}

Extrinsics CalibrationWindow::currentExtrinsics() const
{
    Extrinsics extrinsics;
    extrinsics.yawDeg = yawSpin_->value();
    extrinsics.pitchDeg = pitchSpin_->value();
    extrinsics.rollDeg = rollSpin_->value();
    extrinsics.x = xSpin_->value();
    extrinsics.y = ySpin_->value();
    extrinsics.z = zSpin_->value();
    return extrinsics;
}

ProjectionMode CalibrationWindow::currentProjectionMode() const
{
    return projectionModeCombo_->currentIndex() == 0 ? ProjectionMode::Intensity : ProjectionMode::Depth;
}

void CalibrationWindow::updateModeControls()
{
    const bool multiMode = modeCombo_->currentIndex() == 1;
    loadImageButton_->setEnabled(!multiMode);
    loadPointCloudButton_->setEnabled(!multiMode);
    loadImageDirButton_->setEnabled(multiMode);
    loadPointCloudDirButton_->setEnabled(multiMode);
    framesPerViewSpin_->setEnabled(multiMode);
    previousFrameButton_->setEnabled(multiMode && frames_.size() > 1);
    nextFrameButton_->setEnabled(multiMode && frames_.size() > 1);
    if (multiMode && !frames_.empty()) {
        framesPerViewSpin_->setMaximum(static_cast<int>(frames_.size()));
    }
}

void CalibrationWindow::chooseSingleImage()
{
    const QString path = QFileDialog::getOpenFileName(
        this, "选择图像", imageDirectory_, "Images (*.png *.jpg *.jpeg *.bmp)");
    if (path.isEmpty()) {
        return;
    }
    singleImagePath_ = path;
    tryLoadSingleFrame();
}

void CalibrationWindow::chooseSinglePointCloud()
{
    const QString path = QFileDialog::getOpenFileName(
        this, "选择点云", pointCloudDirectory_, "Point Clouds (*.pcd)");
    if (path.isEmpty()) {
        return;
    }
    singlePointCloudPath_ = path;
    tryLoadSingleFrame();
}

void CalibrationWindow::chooseImageDirectory()
{
    const QString path = QFileDialog::getExistingDirectory(this, "选择照片目录", imageDirectory_);
    if (path.isEmpty()) {
        return;
    }
    imageDirectory_ = path;
    tryLoadFramePairs();
}

void CalibrationWindow::choosePointCloudDirectory()
{
    const QString path = QFileDialog::getExistingDirectory(this, "选择 PCD 目录", pointCloudDirectory_);
    if (path.isEmpty()) {
        return;
    }
    pointCloudDirectory_ = path;
    tryLoadFramePairs();
}

void CalibrationWindow::tryLoadSingleFrame()
{
    if (singleImagePath_.isEmpty() || singlePointCloudPath_.isEmpty()) {
        statusBar()->showMessage("请选择一张照片和一个 PCD");
        return;
    }
    loadFrame(singleImagePath_, singlePointCloudPath_);
    updateFrameLabel();
}

void CalibrationWindow::tryLoadFramePairs(bool interactive)
{
    if (imageDirectory_.isEmpty() || pointCloudDirectory_.isEmpty()) {
        statusBar()->showMessage("请选择照片目录和 PCD 目录");
        return;
    }

    if (!QDir(imageDirectory_).exists() || !QDir(pointCloudDirectory_).exists()) {
        statusBar()->showMessage("默认数据目录不存在: data/image 或 data/pcd");
        return;
    }

    const auto images = filesByStem(imageDirectory_, imageFilters());
    const auto clouds = filesByStem(pointCloudDirectory_, pointCloudFilters());
    frames_.clear();
    for (auto it = images.constBegin(); it != images.constEnd(); ++it) {
        if (clouds.contains(it.key())) {
            frames_.push_back({it.key(), it.value(), clouds.value(it.key())});
        }
    }

    if (frames_.empty()) {
        if (interactive) {
            QMessageBox::warning(this, "未找到匹配数据", "没有找到同名的图像和 PCD");
        } else {
            statusBar()->showMessage("默认目录中未找到匹配的图像和 PCD");
        }
        updateModeControls();
        return;
    }

    const int missingClouds = images.size() - static_cast<int>(frames_.size());
    const int missingImages = clouds.size() - static_cast<int>(frames_.size());
    if (interactive && (missingClouds > 0 || missingImages > 0)) {
        QMessageBox::information(
            this,
            "匹配提示",
            QString("%1 images have no same-name point cloud\n%2 point clouds have no same-name image")
                .arg(missingClouds)
                .arg(missingImages));
    }

    currentFrameIndex_ = 0;
    loadCurrentView();
    updateModeControls();
}

void CalibrationWindow::previousFrame()
{
    if (frames_.empty()) {
        return;
    }
    const int step = std::max(1, framesPerViewSpin_->value());
    currentFrameIndex_ = (currentFrameIndex_ - step + static_cast<int>(frames_.size())) % static_cast<int>(frames_.size());
    loadCurrentView();
}

void CalibrationWindow::nextFrame()
{
    if (frames_.empty()) {
        return;
    }
    const int step = std::max(1, framesPerViewSpin_->value());
    currentFrameIndex_ = (currentFrameIndex_ + step) % static_cast<int>(frames_.size());
    loadCurrentView();
}

void CalibrationWindow::loadCurrentView()
{
    if (frames_.empty()) {
        return;
    }
    const auto& frame = frames_.at(static_cast<size_t>(currentFrameIndex_));
    loadFrame(frame.imagePath, frame.pointCloudPath);
    updateFrameLabel();
}

void CalibrationWindow::loadFrame(const QString& imagePath, const QString& pointCloudPath)
{
    try {
        const cv::Mat image = cv::imread(imagePath.toStdString(), cv::IMREAD_COLOR);
        if (image.empty()) {
            throw std::runtime_error(("Failed to read image: " + imagePath).toStdString());
        }
        loadedPointCount_ = readPcd(pointCloudPath).size();
    } catch (const std::exception& error) {
        QMessageBox::critical(this, "加载失败", error.what());
        return;
    }

    statusBar()->showMessage(QString("Loaded %1 points").arg(loadedPointCount_));
    requestProjection();
}

void CalibrationWindow::updateFrameLabel()
{
    const auto visibleFrames = framesForCurrentView();
    if (visibleFrames.empty()) {
        frameLabel_->setText("当前帧: -");
        return;
    }

    if (modeCombo_->currentIndex() == 0) {
        frameLabel_->setText(
            "当前帧: " + QFileInfo(visibleFrames.front().imagePath).fileName() + " / "
            + QFileInfo(visibleFrames.front().pointCloudPath).fileName());
        return;
    }

    QStringList names;
    for (const auto& frame : visibleFrames) {
        names << frame.stem;
    }
    frameLabel_->setText(
        QString("当前组: 起始 %1/%2\n%3")
            .arg(currentFrameIndex_ + 1)
            .arg(frames_.size())
            .arg(names.join(", ")));
}

std::vector<FramePair> CalibrationWindow::framesForCurrentView() const
{
    if (modeCombo_->currentIndex() == 0) {
        if (singleImagePath_.isEmpty() || singlePointCloudPath_.isEmpty()) {
            return {};
        }
        return {{QFileInfo(singleImagePath_).completeBaseName(), singleImagePath_, singlePointCloudPath_}};
    }

    if (frames_.empty()) {
        return {};
    }

    const int count = std::min(framesPerViewSpin_->value(), static_cast<int>(frames_.size()));
    std::vector<FramePair> result;
    result.reserve(static_cast<size_t>(count));
    for (int offset = 0; offset < count; ++offset) {
        const int index = (currentFrameIndex_ + offset) % static_cast<int>(frames_.size());
        result.push_back(frames_.at(static_cast<size_t>(index)));
    }
    return result;
}

void CalibrationWindow::requestProjection()
{
    if (framesForCurrentView().empty()) {
        return;
    }
    if (projectionWatcher_.isRunning()) {
        projectionDirty_ = true;
        return;
    }
    startProjection();
}

void CalibrationWindow::startProjection()
{
    projectionDirty_ = false;
    const ProjectionJob job{
        framesForCurrentView(),
        currentExtrinsics(),
        config_,
        currentProjectionMode(),
    };
    statusBar()->showMessage("Projecting in background thread...");
    projectionWatcher_.setFuture(QtConcurrent::run([job]() {
        return runProjectionJob(job);
    }));
}

void CalibrationWindow::finishProjection()
{
    showProjections(projectionWatcher_.result());
    statusBar()->showMessage("Projection updated");
    if (projectionDirty_) {
        startProjection();
    }
}

bool CalibrationWindow::eventFilter(QObject* watched, QEvent* event)
{
    if (event->type() == QEvent::FocusIn || event->type() == QEvent::Enter) {
        if (auto* spinBox = qobject_cast<QDoubleSpinBox*>(watched)) {
            const QList<QDoubleSpinBox*> extrinsicSpins = {yawSpin_, pitchSpin_, rollSpin_, xSpin_, ySpin_, zSpin_};
            if (extrinsicSpins.contains(spinBox)) {
                updateExtrinsicStepHint(spinBox);
            }
        } else if (watched == coarseMinusButton_ || watched == coarsePlusButton_) {
            updateExtrinsicStepHint(focusedExtrinsicSpin_);
        }
    }

    if (event->type() == QEvent::Enter) {
        if (auto* view = qobject_cast<ZoomableImageView*>(watched)) {
            activeImageView_ = view;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

ZoomableImageView* CalibrationWindow::currentImageView() const
{
    if (activeImageView_ != nullptr) {
        return activeImageView_;
    }
    if (!gridViews_.empty()) {
        return gridViews_.front();
    }
    return singleImageView_;
}

void CalibrationWindow::showProjections(const std::vector<cv::Mat>& images)
{
    if (images.empty()) {
        return;
    }

    if (images.size() == 1) {
        gridScrollArea_->hide();
        singleImageView_->show();
        singleImageView_->setImageBgr(images.front());
        activeImageView_ = singleImageView_;
        return;
    }

    singleImageView_->hide();
    gridScrollArea_->show();
    rebuildGridViews(images);
}

void CalibrationWindow::rebuildGridViews(const std::vector<cv::Mat>& images)
{
    while (QLayoutItem* item = gridLayout_->takeAt(0)) {
        if (item->widget() != nullptr) {
            item->widget()->deleteLater();
        }
        delete item;
    }
    gridViews_.clear();

    const auto visibleFrames = framesForCurrentView();
    const int columns = gridColumnsForCount(static_cast<int>(images.size()));
    for (size_t index = 0; index < images.size(); ++index) {
        auto* cell = new QWidget;
        auto* cellLayout = new QVBoxLayout(cell);
        cellLayout->setContentsMargins(0, 0, 0, 0);
        cellLayout->setSpacing(4);

        const QString title = index < visibleFrames.size() ? visibleFrames[index].stem : QString("Frame %1").arg(index + 1);
        auto* titleLabel = new QLabel(title);
        titleLabel->setAlignment(Qt::AlignCenter);
        titleLabel->setStyleSheet("color: white;");

        auto* view = new ZoomableImageView;
        view->setMinimumSize(320, 240);
        view->setImageBgr(images[index]);
        view->installEventFilter(this);
        gridViews_.push_back(view);

        cellLayout->addWidget(titleLabel);
        cellLayout->addWidget(view, 1);

        const int row = static_cast<int>(index) / columns;
        const int column = static_cast<int>(index) % columns;
        gridLayout_->addWidget(cell, row, column);
    }

    if (!gridViews_.empty()) {
        activeImageView_ = gridViews_.front();
    }
}

void CalibrationWindow::onProjectionModeChanged()
{
    requestProjection();
}

void CalibrationWindow::onFramesPerViewChanged()
{
    updateFrameLabel();
    requestProjection();
}

void CalibrationWindow::zoomIn()
{
    if (auto* view = currentImageView()) {
        view->zoomBy(1.2);
    }
}

void CalibrationWindow::zoomOut()
{
    if (auto* view = currentImageView()) {
        view->zoomBy(1.0 / 1.2);
    }
}

void CalibrationWindow::resetZoom()
{
    if (auto* view = currentImageView()) {
        view->resetZoom();
    }
}

void CalibrationWindow::adjustFocusedExtrinsic(int direction)
{
    auto* spinBox = qobject_cast<QDoubleSpinBox*>(QApplication::focusWidget());
    const QList<QDoubleSpinBox*> extrinsicSpins = {yawSpin_, pitchSpin_, rollSpin_, xSpin_, ySpin_, zSpin_};
    if (spinBox == nullptr || !extrinsicSpins.contains(spinBox)) {
        spinBox = focusedExtrinsicSpin_;
    }
    if (spinBox == nullptr) {
        statusBar()->showMessage("请先点击要微调的外参输入框");
        return;
    }

    spinBox->setValue(spinBox->value() + direction * 10.0 * spinBox->singleStep());
    updateExtrinsicStepHint(spinBox);
}

void CalibrationWindow::updateExtrinsicStepHint(QDoubleSpinBox* spinBox)
{
    if (spinBox == nullptr) {
        extrinsicStepHintLabel_->setText("点击外参项查看微调步长");
        coarseMinusButton_->setText("− ×10");
        coarsePlusButton_->setText("+ ×10");
        return;
    }

    focusedExtrinsicSpin_ = spinBox;

    QString fieldName;
    if (spinBox == yawSpin_) {
        fieldName = "Yaw Z";
    } else if (spinBox == pitchSpin_) {
        fieldName = "Pitch Y";
    } else if (spinBox == rollSpin_) {
        fieldName = "Roll X";
    } else if (spinBox == xSpin_) {
        fieldName = "X";
    } else if (spinBox == ySpin_) {
        fieldName = "Y";
    } else if (spinBox == zSpin_) {
        fieldName = "Z";
    }

    const double fineStep = spinBox->singleStep();
    const double coarseStep = fineStep * 10.0;
    const bool isAngle = spinBox == yawSpin_ || spinBox == pitchSpin_ || spinBox == rollSpin_;

    if (isAngle) {
        extrinsicStepHintLabel_->setText(
            QString("当前: %1 | 箭头微调: ±%2° | 粗调按钮: ±%3°")
                .arg(fieldName)
                .arg(fineStep, 0, 'f', 2)
                .arg(coarseStep, 0, 'f', 2));
        coarseMinusButton_->setText(QString("− %1°").arg(coarseStep, 0, 'f', 2));
        coarsePlusButton_->setText(QString("+ %1°").arg(coarseStep, 0, 'f', 2));
        return;
    }

    extrinsicStepHintLabel_->setText(
        QString("当前: %1 | 箭头微调: ±%2 m | 粗调按钮: ±%3 m")
            .arg(fieldName)
            .arg(fineStep, 0, 'f', 3)
            .arg(coarseStep, 0, 'f', 3));
    coarseMinusButton_->setText(QString("− %1 m").arg(coarseStep, 0, 'f', 3));
    coarsePlusButton_->setText(QString("+ %1 m").arg(coarseStep, 0, 'f', 3));
}

void CalibrationWindow::coarseAdjustMinus()
{
    adjustFocusedExtrinsic(-1);
}

void CalibrationWindow::coarseAdjustPlus()
{
    adjustFocusedExtrinsic(1);
}

void CalibrationWindow::saveExtrinsics()
{
    const QString path = QFileDialog::getSaveFileName(this, "保存外参", "extrinsics.txt", "Text Files (*.txt)");
    if (path.isEmpty()) {
        return;
    }

    try {
        saveExtrinsicsText(path, currentExtrinsics(), matrixRadio_->isChecked());
    } catch (const std::exception& error) {
        QMessageBox::critical(this, "保存失败", error.what());
        return;
    }
    QMessageBox::information(this, "保存成功", "外参已保存至:\n" + path);
}
