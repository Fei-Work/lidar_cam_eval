#pragma once

#include <QString>
#include <vector>

#include "Types.h"

std::vector<LidarPoint> readPcd(const QString& path);
