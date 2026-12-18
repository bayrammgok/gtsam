# GNC correlated loop experiment

Base c91c76b0aee2e335d8871f49f1a6b218dc7b96fa. Candidate 9d37ab0dd6fbb4929ad68e002dc5ede3ded35d15.

Use a Release GTSAM build with bundled Eigen and TBB on Linux. From this directory, set S to the candidate source, B to its build and OLD to a directory containing the base gtsam/nonlinear/GncOptimizer.h. Only the template header differs in library code.

```bash
set -eo pipefail
git -C "$S" show c91c76b0aee2e335d8871f49f1a6b218dc7b96fa:gtsam/nonlinear/GncOptimizer.h > base.h
mkdir -p "$OLD/gtsam/nonlinear"
cp base.h "$OLD/gtsam/nonlinear/GncOptimizer.h"
for k in old src; do
  include="$S"
  if [ "$k" = old ]; then include="$OLD"; fi
  c++ -std=c++17 -O3 -DNDEBUG -I"$include" -I"$S" -I"$B" -I"$S/gtsam/3rdparty/metis/include" -isystem "$S/gtsam/3rdparty" -isystem "$S/gtsam/3rdparty/Eigen" corridor.cpp -L"$B/gtsam" -Wl,-rpath,"$B/gtsam" -lgtsam -ltbb -o "$k-run"
  "./$k-run" > "$k-laps.csv"
done
python3 gnc-figure.py
```

The figure uses NumPy and Matplotlib. The CSV files contain 40 matched seeds reused over ten parameter settings. The final position columns are in metres. gnc_m and lm_m measure distance to truth. delta_m measures distance between solutions. This comparison requires unit final weights. Noise draws can vary across standard library implementations.

For graph construction timings, run each binary with one argument (0, 10 or 100 for approximate percentage of dense factors). Each process warms up with 50 graph constructions and prints 20 batches of ten as microseconds per construction. Alternate revision order over eight repetitions on the same CPU core.
