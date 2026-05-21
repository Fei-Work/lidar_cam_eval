#include "Projection.h"

#include <QFile>
#include <QTextStream>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace {

constexpr double kPi = 3.14159265358979323846;

double degToRad(double degrees)
{
    return degrees * kPi / 180.0;
}

std::array<cv::Scalar, 256> buildColorLut()
{
    cv::Mat values(1, 256, CV_8UC1);
    for (int index = 0; index < 256; ++index) {
        values.at<uchar>(0, index) = static_cast<uchar>(index);
    }
    cv::Mat color;
    cv::applyColorMap(values, color, cv::COLORMAP_JET);

    std::array<cv::Scalar, 256> lut;
    for (int index = 0; index < 256; ++index) {
        const auto pixel = color.at<cv::Vec3b>(0, index);
        lut[static_cast<size_t>(index)] = cv::Scalar(pixel[0], pixel[1], pixel[2]);
    }
    return lut;
}

struct ProjectedPoint {
    cv::Point2f imagePoint;
    float depth = 0.f;
    float intensity = 0.f;
};

cv::Matx44d invertRigidTransform(const cv::Matx44d& transform)
{
    cv::Matx33d rotation;
    cv::Vec3d translation;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            rotation(row, col) = transform(row, col);
        }
        translation[row] = transform(row, 3);
    }

    const cv::Matx33d rotationInverse = rotation.t();
    const cv::Vec3d translationInverse = -(rotationInverse * translation);

    cv::Matx44d inverse = cv::Matx44d::eye();
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            inverse(row, col) = rotationInverse(row, col);
        }
        inverse(row, 3) = translationInverse[row];
    }
    return inverse;
}

std::vector<ProjectedPoint> projectVisiblePoints(
    const std::vector<LidarPoint>& pointsLidar,
    const Extrinsics& extrinsics,
    const CameraConfig& config,
    cv::Size imageSize)
{
    const auto cam2lidar = transformMatrix(extrinsics);
    const auto lidar2cam = invertRigidTransform(cam2lidar);

    cv::Matx33d rotation;
    cv::Vec3d translation;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            rotation(row, col) = lidar2cam(row, col);
        }
        translation[row] = lidar2cam(row, 3);
    }

    const int step = config.projection.maxPoints > 0 && static_cast<int>(pointsLidar.size()) > config.projection.maxPoints
                         ? std::ceil(static_cast<double>(pointsLidar.size()) / config.projection.maxPoints)
                         : 1;

    std::vector<cv::Point3f> pointsCamera;
    std::vector<float> intensities;
    pointsCamera.reserve(pointsLidar.size() / step + 1);
    intensities.reserve(pointsLidar.size() / step + 1);

    for (size_t index = 0; index < pointsLidar.size(); index += static_cast<size_t>(step)) {
        const auto& point = pointsLidar[index];
        const cv::Vec3d lidar(point.position.x, point.position.y, point.position.z);
        const cv::Vec3d camera = rotation * lidar + translation;
        if (camera[2] <= config.projection.minCameraZ) {
            continue;
        }
        pointsCamera.emplace_back(static_cast<float>(camera[0]), static_cast<float>(camera[1]), static_cast<float>(camera[2]));
        intensities.push_back(point.intensity);
    }

    if (pointsCamera.empty()) {
        return {};
    }

    std::vector<cv::Point2f> imagePoints;
    cv::projectPoints(pointsCamera, cv::Vec3d::all(0.0), cv::Vec3d::all(0.0), config.cameraMatrix, config.distCoeffs, imagePoints);

    std::vector<ProjectedPoint> projected;
    projected.reserve(imagePoints.size());
    for (size_t index = 0; index < imagePoints.size(); ++index) {
        const int u = static_cast<int>(std::round(imagePoints[index].x));
        const int v = static_cast<int>(std::round(imagePoints[index].y));
        if (u < 0 || u >= imageSize.width || v < 0 || v >= imageSize.height) {
            continue;
        }
        projected.push_back({imagePoints[index], pointsCamera[index].z, intensities[index]});
    }
    return projected;
}

void drawIntensityProjection(cv::Mat& output, const std::vector<ProjectedPoint>& projected, int radius)
{
    if (projected.empty()) {
        return;
    }

    static const auto colorLut = buildColorLut();

    float minIntensity = std::numeric_limits<float>::max();
    float maxIntensity = std::numeric_limits<float>::lowest();
    for (const auto& point : projected) {
        minIntensity = std::min(minIntensity, point.intensity);
        maxIntensity = std::max(maxIntensity, point.intensity);
    }
    const float intensityRange = std::max(1e-9f, maxIntensity - minIntensity);

    for (const auto& point : projected) {
        const int u = static_cast<int>(std::round(point.imagePoint.x));
        const int v = static_cast<int>(std::round(point.imagePoint.y));
        const float normalized = (point.intensity - minIntensity) / intensityRange;
        const int colorIndex = std::clamp(static_cast<int>(std::round(normalized * 255.f)), 0, 255);
        cv::circle(output, cv::Point(u, v), radius, colorLut[static_cast<size_t>(colorIndex)], -1, cv::LINE_AA);
    }
}

void drawDepthProjection(cv::Mat& output, const std::vector<ProjectedPoint>& projected, int radius)
{
    if (projected.empty()) {
        return;
    }

    static const auto colorLut = buildColorLut();

    float minDepth = std::numeric_limits<float>::max();
    float maxDepth = std::numeric_limits<float>::lowest();
    for (const auto& point : projected) {
        minDepth = std::min(minDepth, point.depth);
        maxDepth = std::max(maxDepth, point.depth);
    }
    const float depthRange = std::max(1e-9f, maxDepth - minDepth);

    for (const auto& point : projected) {
        const int u = static_cast<int>(std::round(point.imagePoint.x));
        const int v = static_cast<int>(std::round(point.imagePoint.y));
        const float normalized = (point.depth - minDepth) / depthRange;
        const int colorIndex = std::clamp(static_cast<int>(std::round(normalized * 255.f)), 0, 255);
        cv::circle(output, cv::Point(u, v), radius, colorLut[static_cast<size_t>(colorIndex)], -1, cv::LINE_AA);
    }
}

}  // namespace

cv::Matx33d rotationMatrixZyx(const Extrinsics& extrinsics)
{
    const double z = degToRad(extrinsics.yawDeg);
    const double y = degToRad(extrinsics.pitchDeg);
    const double x = degToRad(extrinsics.rollDeg);

    const cv::Matx33d rz(
        std::cos(z), -std::sin(z), 0.0,
        std::sin(z), std::cos(z), 0.0,
        0.0, 0.0, 1.0);
    const cv::Matx33d ry(
        std::cos(y), 0.0, std::sin(y),
        0.0, 1.0, 0.0,
        -std::sin(y), 0.0, std::cos(y));
    const cv::Matx33d rx(
        1.0, 0.0, 0.0,
        0.0, std::cos(x), -std::sin(x),
        0.0, std::sin(x), std::cos(x));

    return rz * ry * rx;
}

cv::Matx44d transformMatrix(const Extrinsics& extrinsics)
{
    const auto rotation = rotationMatrixZyx(extrinsics);
    cv::Matx44d transform = cv::Matx44d::eye();
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            transform(row, col) = rotation(row, col);
        }
    }
    transform(0, 3) = extrinsics.x;
    transform(1, 3) = extrinsics.y;
    transform(2, 3) = extrinsics.z;
    return transform;
}

cv::Mat composeImageGrid(const std::vector<cv::Mat>& images)
{
    if (images.empty()) {
        return {};
    }
    if (images.size() == 1) {
        return images.front();
    }

    int maxWidth = 0;
    int maxHeight = 0;
    for (const auto& image : images) {
        maxWidth = std::max(maxWidth, image.cols);
        maxHeight = std::max(maxHeight, image.rows);
    }

    const int columns = std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(images.size())))));
    const int rows = static_cast<int>((images.size() + static_cast<size_t>(columns) - 1) / static_cast<size_t>(columns));
    cv::Mat canvas = cv::Mat::zeros(rows * maxHeight, columns * maxWidth, images.front().type());

    for (size_t index = 0; index < images.size(); ++index) {
        cv::Mat padded = cv::Mat::zeros(maxHeight, maxWidth, images.front().type());
        images[index].copyTo(padded(cv::Rect(0, 0, images[index].cols, images[index].rows)));
        const int row = static_cast<int>(index) / columns;
        const int column = static_cast<int>(index) % columns;
        padded.copyTo(canvas(cv::Rect(column * maxWidth, row * maxHeight, maxWidth, maxHeight)));
    }
    return canvas;
}

cv::Mat renderProjection(
    const cv::Mat& imageBgr,
    const std::vector<LidarPoint>& pointsLidar,
    const Extrinsics& extrinsics,
    const CameraConfig& config,
    ProjectionMode mode)
{
    cv::Mat output = imageBgr.clone();
    if (imageBgr.empty() || pointsLidar.empty()) {
        return output;
    }

    const auto projected = projectVisiblePoints(pointsLidar, extrinsics, config, imageBgr.size());
    const int radius = std::max(1, config.projection.pointRadius);
    if (mode == ProjectionMode::Intensity) {
        drawIntensityProjection(output, projected, radius);
    } else {
        drawDepthProjection(output, projected, radius);
    }
    return output;
}

void saveExtrinsicsText(const QString& path, const Extrinsics& extrinsics, bool asMatrix)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        throw std::runtime_error(("Failed to save extrinsics: " + path).toStdString());
    }

    QTextStream stream(&file);
    if (asMatrix) {
        const auto transform = transformMatrix(extrinsics);
        stream << "# Transformation Matrix 4x4 (cam2lidar)\n";
        stream << "# Euler order: zyx, angles unit: deg, translation unit: m\n";
        for (int row = 0; row < 4; ++row) {
            for (int col = 0; col < 4; ++col) {
                stream << QString::number(transform(row, col), 'f', 8);
                stream << (col == 3 ? "\n" : " ");
            }
        }
        return;
    }

    stream << "# Extrinsics (cam2lidar)\n";
    stream << "# Euler order: zyx, angles unit: deg, translation unit: m\n";
    stream << "yaw:   " << QString::number(extrinsics.yawDeg, 'f', 2) << "\n";
    stream << "pitch: " << QString::number(extrinsics.pitchDeg, 'f', 2) << "\n";
    stream << "roll:  " << QString::number(extrinsics.rollDeg, 'f', 2) << "\n";
    stream << "x:     " << QString::number(extrinsics.x, 'f', 3) << "\n";
    stream << "y:     " << QString::number(extrinsics.y, 'f', 3) << "\n";
    stream << "z:     " << QString::number(extrinsics.z, 'f', 3) << "\n";
}
