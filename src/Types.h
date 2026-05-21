#pragma once

#include <QString>
#include <opencv2/core.hpp>

enum class ProjectionMode {
    Intensity,
    Depth,
};

struct Extrinsics {
    double yawDeg = -90.0;
    double pitchDeg = 0.0;
    double rollDeg = -90.0;
    double x = 0.102;
    double y = 0.05;
    double z = -0.32;
};

struct ProjectionOptions {
    double minCameraZ = 0.1;
    int pointRadius = 2;
    int maxPoints = 120000;
};

struct CameraConfig {
    cv::Matx33d cameraMatrix = cv::Matx33d::eye();
    cv::Mat distCoeffs;
    QString eulerOrder = "zyx";
    Extrinsics defaultExtrinsics;
    ProjectionOptions projection;
};

struct LidarPoint {
    cv::Point3f position;
    float intensity = 0.f;
};

struct FramePair {
    QString stem;
    QString imagePath;
    QString pointCloudPath;
};

