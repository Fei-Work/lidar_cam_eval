#include "Config.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <stdexcept>

namespace {

QJsonArray requireArray(const QJsonObject& object, const QString& key)
{
    const auto value = object.value(key);
    if (!value.isArray()) {
        throw std::runtime_error(("Missing array: " + key).toStdString());
    }
    return value.toArray();
}

double arrayValue(const QJsonArray& values, int index)
{
    if (index >= values.size() || !values.at(index).isDouble()) {
        throw std::runtime_error("Invalid numeric array value");
    }
    return values.at(index).toDouble();
}

}  // namespace

CameraConfig loadCameraConfig(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        throw std::runtime_error(("Failed to open config: " + path).toStdString());
    }

    QJsonParseError parseError;
    const auto document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        throw std::runtime_error(("Config must be JSON-compatible YAML: " + parseError.errorString()).toStdString());
    }

    const auto root = document.object();
    const auto cameraMatrixArray = requireArray(root, "camera_matrix");
    if (cameraMatrixArray.size() != 3) {
        throw std::runtime_error("camera_matrix must have 3 rows");
    }

    CameraConfig config;
    for (int row = 0; row < 3; ++row) {
        const auto rowArray = cameraMatrixArray.at(row).toArray();
        if (rowArray.size() != 3) {
            throw std::runtime_error("camera_matrix rows must have 3 values");
        }
        for (int col = 0; col < 3; ++col) {
            config.cameraMatrix(row, col) = arrayValue(rowArray, col);
        }
    }

    const auto distArray = requireArray(root, "dist_coeffs");
    config.distCoeffs = cv::Mat(1, distArray.size(), CV_64F);
    for (int index = 0; index < distArray.size(); ++index) {
        config.distCoeffs.at<double>(0, index) = arrayValue(distArray, index);
    }

    const auto extrinsicsObject = root.value("default_extrinsics").toObject();
    config.eulerOrder = extrinsicsObject.value("euler_order").toString("zyx").toLower();
    if (config.eulerOrder != "zyx") {
        throw std::runtime_error("C++ calibration UI currently expects euler_order=zyx");
    }

    const QString frame = extrinsicsObject.value("frame").toString("cam2lidar").toLower();
    if (frame != "cam2lidar") {
        throw std::runtime_error("C++ calibration UI currently expects default_extrinsics.frame=cam2lidar");
    }

    const auto angles = extrinsicsObject.value("angles_deg").toArray();
    const auto translation = extrinsicsObject.value("translation_m").toArray();
    if (angles.size() != 3 || translation.size() != 3) {
        throw std::runtime_error("default_extrinsics requires 3 angles and 3 translation values");
    }
    config.defaultExtrinsics.yawDeg = arrayValue(angles, 0);
    config.defaultExtrinsics.pitchDeg = arrayValue(angles, 1);
    config.defaultExtrinsics.rollDeg = arrayValue(angles, 2);
    config.defaultExtrinsics.x = arrayValue(translation, 0);
    config.defaultExtrinsics.y = arrayValue(translation, 1);
    config.defaultExtrinsics.z = arrayValue(translation, 2);

    const auto projectionObject = root.value("projection").toObject();
    config.projection.minCameraZ = projectionObject.value("min_camera_z_m").toDouble(0.1);
    config.projection.pointRadius = projectionObject.value("point_radius_px").toInt(2);
    config.projection.maxPoints = projectionObject.value("max_points").toInt(120000);
    return config;
}

