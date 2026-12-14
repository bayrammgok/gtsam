# IMU experiments

These synthetic experiments use GTSAM 1329a0dd2c232b2826aedbde6a64088a260f7da4 as the reference. Run probe.cpp on the reference and on 3df04d3e0580e96af2babcea28c20649e3674bee. The interval benchmark was recorded with both changes applied (tree 13c3a8f8f0ed04f77da4eefc6c10801aee42b60c). To recreate that tree, start at the bias fix and cherry-pick 98f3c8b68c745cb20b2265f691646829e9b22af4.

Run from the GTSAM root with the experiment files in ../imu-public. The original host used GCC 13.3, WSL2, six logical CPUs, bundled Eigen and TBB.

~~~sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
cmake --build build --target gtsam -j 3
g++ -std=c++17 -O2 -DNDEBUG -I. -Ibuild -isystem gtsam/3rdparty/Eigen ../imu-public/probe.cpp -Lbuild/gtsam -Wl,-rpath,$PWD/build/gtsam -lgtsam -ltbb -o build/probe
build/probe
# With both changes applied
g++ -std=c++17 -O3 -DNDEBUG -I. -Ibuild -isystem gtsam/3rdparty/Eigen ../imu-public/parallel.cpp -Lbuild/gtsam -Wl,-rpath,$PWD/build/gtsam -lgtsam -ltbb -pthread -o build/parallel
for n in 32 128 512 2048 8192; do build/parallel "$n"; done
~~~

The two probe CSVs record the original and corrected runs. The four numbered CSVs and parallel.csv (8192 samples) contain the timing trials. The ratio in summary.csv divides the median serial time by the median four-way time for each backend and window size. Timings depend on the host. Run python plots.py from this directory with Matplotlib installed to redraw both figures.
