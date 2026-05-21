#include "PcdReader.h"

#include <QFile>
#include <QRegExp>
#include <QTextStream>
#include <stdexcept>

std::vector<LidarPoint> readPcd(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        throw std::runtime_error(("Failed to open PCD: " + path).toStdString());
    }

    QTextStream stream(&file);
    bool isAscii = false;
    int pointCount = 0;
    QStringList fields;
    while (!stream.atEnd()) {
        const QString line = stream.readLine().trimmed();
        if (line.startsWith("FIELDS")) {
            fields = line.mid(6).trimmed().split(QRegExp("\\s+"), QString::SkipEmptyParts);
        }
        if (line.startsWith("POINTS")) {
            pointCount = line.section(' ', 1, 1).toInt();
        }
        if (line.startsWith("DATA")) {
            isAscii = line.contains("ascii", Qt::CaseInsensitive);
            break;
        }
    }

    if (!isAscii) {
        throw std::runtime_error("Only ASCII PCD files are supported by the lightweight C++ reader");
    }

    const int xIndex = fields.indexOf("x");
    const int yIndex = fields.indexOf("y");
    const int zIndex = fields.indexOf("z");
    int intensityIndex = fields.indexOf("intensity");
    if (intensityIndex < 0) {
        intensityIndex = fields.indexOf("i");
    }

    std::vector<LidarPoint> points;
    if (pointCount > 0) {
        points.reserve(static_cast<size_t>(pointCount));
    }

    while (!stream.atEnd()) {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty()) {
            continue;
        }

        const auto parts = line.split(QRegExp("\\s+"), QString::SkipEmptyParts);
        if (parts.size() < 3) {
            continue;
        }

        const auto readField = [&](int index) -> float {
            if (index >= 0 && index < parts.size()) {
                return parts[index].toFloat();
            }
            return 0.f;
        };

        LidarPoint point;
        if (xIndex >= 0 && yIndex >= 0 && zIndex >= 0) {
            point.position = cv::Point3f(readField(xIndex), readField(yIndex), readField(zIndex));
            point.intensity = readField(intensityIndex);
        } else {
            point.position = cv::Point3f(parts[0].toFloat(), parts[1].toFloat(), parts[2].toFloat());
            if (parts.size() >= 4) {
                point.intensity = parts[3].toFloat();
            }
        }
        points.push_back(point);
    }
    return points;
}
