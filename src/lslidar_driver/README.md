# N10_P memory-safety repair

The UART N10_P path previously mapped 0 degrees to index `count`, outside the
LaserScan arrays. Packet processing could also delete a borrowed `new[]` buffer,
and polling deleted that buffer again with scalar `delete`. Sweep size and timing
were shared with the publisher without a coherent snapshot.

The repair bounds full-scan indices, keeps packet ownership in polling, rejects
oversized packets/replay lines, snapshots sweep data under one mutex and joins
the publishing thread on normal ROS shutdown. No chassis or navigation settings
are changed. The removed SIGINT handler previously called `abort()`.

Build and offline regression checks (no serial hardware is opened by the tests):

```bash
source /root/digua/scripts/setup_env.bash
cd /root/digua
colcon build --packages-select lslidar_driver
colcon test --packages-select lslidar_driver --event-handlers console_direct+
colcon test-result --test-result-base build/lslidar_driver --verbose
```

For AddressSanitizer, use a separate build directory, never the deployed binary:

```bash
cmake -S /root/digua/src/lslidar_driver -B /tmp/lslidar-asan \
  -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS='-fsanitize=address -fno-omit-frame-pointer -fno-sized-deallocation' \
  -DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address
cmake --build /tmp/lslidar-asan --parallel 1
ASAN_OPTIONS=detect_leaks=0 ctest --test-dir /tmp/lslidar-asan --output-on-failure
```

`-fno-sized-deallocation` avoids a sized-delete report in Humble's type-erased
`rclcpp::allocator::retyped_deallocate<char>` before driver initialization. ASan
buffer bounds, use-after-free, allocation-family mismatch and double-free checks
remain enabled; this flag is only for the separate test build.

The installed Humble executor also has a sized-delete mismatch in the prebuilt
`retyped_reallocate<void*>` library code. A live ASan test may therefore additionally
require `ASAN_OPTIONS=detect_leaks=0:new_delete_type_mismatch=0`. This excludes only
sized-delete type/size reports; allocation-family mismatch, double-free and
heap-buffer-overflow detectors must remain enabled. Do not use sanitizer test
options in the production launch environment.

Replay covers invalid returns, a sweep containing exactly 0/360 degrees and an
oversized text packet. The pure index test includes all 0.01-degree steps for
several scan sizes. `test/check_scan_stream.py` is a read-only 60-second check
of live `/scan` geometry, freshness and finite returns in the selected ROS domain.

These checks do not validate vehicle motion, map localization or other lidar
models. Keep navigation stopped until localization is independently confirmed.
