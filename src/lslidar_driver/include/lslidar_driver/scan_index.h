#ifndef LSLIDAR_SCAN_INDEX_H
#define LSLIDAR_SCAN_INDEX_H

#include <cmath>

namespace lslidar_driver {
inline int fullScanIndex(double degree, int count)
{
    if (count < 2 || !std::isfinite(degree) || degree < 0. || degree > 360.)
        return -1;
    const int index = static_cast<int>(std::lround((360. - degree) * count / 360.));
    // 0/360 degrees is bin zero, never the one-past-the-end element.
    return index == count ? 0 : index;
}
}
#endif
