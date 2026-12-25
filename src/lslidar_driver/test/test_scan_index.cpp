#include "lslidar_driver/scan_index.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <limits>
#include <vector>

int main()
{
    for (int count : {2, 16, 529, 2000}) {
        std::vector<float> ranges(count);
        for (int step = 0; step <= 36000; ++step) {
            const int i = lslidar_driver::fullScanIndex(step / 100., count);
            assert(i >= 0 && i < count);
            ranges.at(i) = 1.;
        }
        assert(lslidar_driver::fullScanIndex(0., count) == 0);
        assert(lslidar_driver::fullScanIndex(360., count) == 0);
    }
    assert(lslidar_driver::fullScanIndex(-1., 529) == -1);
    assert(lslidar_driver::fullScanIndex(361., 529) == -1);
    assert(lslidar_driver::fullScanIndex(std::numeric_limits<double>::quiet_NaN(), 529) == -1);
    assert(lslidar_driver::fullScanIndex(0., 0) == -1);
}
