#pragma once

#include <opencv2/core.hpp>
#include <vector>

#include "Types.h"

cv::Matx33d rotationMatrixZyx(const Extrinsics& extrinsics);
cv::Matx44d transformMatrix(const Extrinsics& extrinsics);
cv::Mat renderProjection(
    const cv::Mat& imageBgr,
    const std::vector<LidarPoint>& pointsLidar,
    const Extrinsics& extrinsics,
    const CameraConfig& config,
    ProjectionMode mode);
cv::Mat composeImageGrid(const std::vector<cv::Mat>& images);
void saveExtrinsicsText(const QString& path, const Extrinsics& extrinsics, bool asMatrix);

