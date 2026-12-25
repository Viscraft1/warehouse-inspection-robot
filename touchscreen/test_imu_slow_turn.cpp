// Pure filter regression: no ROS node, topics, serial access, or motor commands.
#include <imu_complementary_filter/complementary_filter.h>
#include <cassert>
#include <cmath>
#include <iostream>

double slow_turn(bool estimate_bias)
{
    imu_tools::ComplementaryFilter filter;
    filter.setDoBiasEstimation(estimate_bias);
    filter.setBiasAlpha(.01);
    for (int i = 0; i < 100; ++i)
        filter.update(0., 0., 9.81, 0., 0., 0., .05);
    for (int i = 0; i < 320; ++i)
        filter.update(0., 0., 9.81, 0., 0., .1, .05);
    double w, x, y, z;
    filter.getOrientation(w, x, y, z);
    return std::atan2(2*(w*z+x*y), 1-2*(y*y+z*z));
}

int main()
{
    const double expected = 1.6;
    const double continuous = slow_turn(true);
    const double fixed = slow_turn(false);
    std::cout << "expected_deg=" << expected*180/M_PI
              << " continuous_bias_deg=" << continuous*180/M_PI
              << " fixed_bias_deg=" << fixed*180/M_PI << '\n';
    assert(std::abs(continuous) < expected*.65);
    assert(std::abs(fixed-expected) < .005);
}
