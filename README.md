<p align="center">
  <a href="https://jaeboklee94.github.io/corridor-mapper/drf.html">
    <img src="assets/echomap-cover.png" width="480" alt="EchoMap · Wall mapping and cooperative SLAM. A radio signal reflects off a curved wall between two vehicles. Open the simulator.">
  </a>
</p>

<div align="center">

[**Open the simulator**](https://jaeboklee94.github.io/corridor-mapper/drf.html) &nbsp; · &nbsp; [Try an experiment](#try-an-experiment) &nbsp; · &nbsp; [Results](#paired-simulation-results) &nbsp; · &nbsp; [Guide](docs/guide.md) &nbsp; · &nbsp; [Run locally](#run-locally)

</div>

**EchoMap** reconstructs curved walls from simulated radio echoes between moving vehicles. Compare two methods on the same scene, then rewind to see where their maps first disagree. Everything runs in your browser.

## Watch a wall take shape

One echo tells you how far a signal travelled. Its reflection point could lie anywhere on an ellipse with the two vehicles at its foci. As the vehicles move, **EchoSpline** uses those changing ellipses to fit a wall.

<p align="center">
  <a href="assets/echomap-replay-42.webp">
    <picture>
      <source media="(prefers-reduced-motion: reduce)" srcset="assets/echomap-snapshot-42.png">
      <img src="assets/echomap-replay-42.webp" width="480" alt="Ten vehicles move past a 100 m wall. The blue EchoSpline estimate grows along the dashed white wall. At snapshot 100, Map F₁ reaches 100.0% for seed 42. Open the full-size replay.">
    </picture>
  </a>
</p>

[**Open this scene**][mapping] and press **Run comparison**. With exact vehicle positions and 0.40 m range noise (SD), EchoSpline reaches **100.0% Map F₁** at snapshot 100. At snapshot 20, precision is already 100%, but the estimate covers only 29.4% of the wall. [View the final map](assets/echomap-snapshot-42.png) · [See intermediate scores](docs/guide.md#reproduce-the-illustrated-run)

## Try an experiment

Each link loads seed **42** with 10 vehicles and 100 snapshots. Press **Run comparison** to start. The menus above the maps let you change either method.

| Question | Open a comparison | What to look for |
| --- | --- | --- |
| Where does the wall disappear? | [EchoSpline vs. WM-P][mapping] | Turn off **WM-P interpolation** to see which fragments have support. |
| How much does a starting survey help? | [Drive vs. Drive + survey][drive] | Compare position error at the first snapshot with trajectory error over the run. Both methods run without access points. |
| Which vehicles should share echoes? | [Adaptive vs. ExtraTrees][selection] | Compare choosing five vehicles before ranging with ranking pairs after acquisition. |

## How EchoSpline estimates a wall

Let $p_i$ and $p_j$ be the vehicle positions and $q(u)$ a curve tracing the wall. An ideal specular echo of length $d$ gives two constraints at a smooth interior contact $q(u^\ast)$. The path length must match the measurement, and its derivative along the wall must vanish.

$$L_{ij}(u) = \lVert q(u)-p_i\rVert_2 + \lVert q(u)-p_j\rVert_2, \quad L_{ij}(u^\ast)=d, \quad L'_{ij}(u^\ast)=0.$$

<p align="center">
  <a href="assets/echo-geometry.png">
    <img src="assets/echo-geometry.png" width="480" alt="The transmitter and receiver sit at the foci of a range ellipse. At the reflection point, the ellipse and the wall share a tangent. The rays make equal angles with the normal.">
  </a>
</p>

The wall and range ellipse share a tangent at the reflection point. In the [default upper-wall experiment][mapping], EchoSpline uses this geometry in three steps.

1. **Estimate contacts.** For each vehicle pair, [compare tangent lines](drf/echospline.mjs#L178-L242) across returns up to eight snapshots apart. At time $t$, only measurements through $t$ are available.
2. **Fit the curve.** Initialise a cubic B-spline with 2 m knot spacing. Predict reflected path lengths on the curve, [match returns to predictions](drf/partial-range-assignment.mjs) and refine the coefficients. Each return can match at most one prediction.
3. **Keep gaps visible.** [Report the fit](drf/echospline.mjs#L453-L465) only within 2 m horizontally of an estimated contact. A gap can mean that the vehicles have seen too little of the wall to reconstruct it.

[WM-P](drf/pspt.mjs) tracks local wall patches. Switching interpolation on and off reveals how much of its map comes from joining those patches.

## Paired simulation results

### A bend recovered from noisy positions

[**Replay seed 104**][showcase] with 10 vehicles, 0.20 m position noise per axis and 0.40 m range noise (standard deviations). EchoSpline follows the wall through the dip at 63 m and up the next bend. WM-P leaves a gap on that rise.

<p align="center">
  <a href="assets/wall-comparison-104.png">
    <img src="assets/wall-comparison-104.png" width="480" alt="Selected run, seed 104 at snapshot 100. The blue EchoSpline curve follows the dashed reference across the 100 m wall, scoring 100.0% Map F₁. WM-P with extended centre spline scores 76.4%.">
  </a>
</p>

This example was selected for EchoSpline’s high final score. WM-P still led at snapshot 70. [Follow both scores over time](docs/guide.md#score-history-for-seed-104).

**What counts as a match?** Map precision measures the fraction of estimated length within 0.4 m of the true wall. Recall measures the fraction of the entire wall within that distance of the estimate, including sections that produced no echoes. Map F₁ is their harmonic mean. A score of 100% allows small geometric errors.

### Across 12 scenes

Ten vehicles follow random routes along a 100 m upper wall. For each seed (420001–420012), all three methods receive the same range sequence and exact positions. Scores are **Map F₁ in percent, mean ± sample SD** at snapshot 100. WM-P uses the extended centre spline. The last column gives the mean paired difference between EchoSpline and WM-P in percentage points, with a 95% t interval.

| Range noise (SD) | EchoSpline | WM-P | GAT + GPR | Difference vs. WM-P |
| ---: | ---: | ---: | ---: | ---: |
| 0.40 m | **99.2 ± 1.3** | 85.8 ± 7.8 | 90.2 ± 6.0 | +13.4 [8.6, 18.3] |
| 0.80 m | **93.7 ± 11.1** | 75.0 ± 8.7 | 10.3 ± 12.4 | +18.7 [9.6, 27.9] |

EchoMap’s **GAT + GPR** adapts the graph-based reflection-point estimator of [Jung et al.](#references) with independently trained models. At 0.80 m the simulator switches from its temporal GAT to a different model. EchoSpline and WM-P also change settings. These rows compare the simulator’s configurations, so the difference between rows includes more than the change in noise.

[Per-seed CSV](validation/paired-map-420001-420012.csv) · [Snapshots 25, 50 and 100](docs/guide.md#range-noise-and-map-coverage) · [Tolerance sensitivity and paired tests](docs/guide.md#scoring-tolerance-and-paired-tests) · [Scoring code](drf/pspt-evaluate.mjs#L82-L104)

<details>
<summary><b>What happens when the position reports are noisy?</b></summary>

The figure above comes from a separate set of 12 seeds (101–112). Range noise stays at 0.40 m. Both WM-P columns use the same estimated patches. Only the second adds interpolation. The units, scoring rule and paired intervals match the table above.

| Position SD per axis | EchoSpline | WM-P patches | WM-P with spline | Difference vs. spline |
| ---: | ---: | ---: | ---: | ---: |
| 0.00 m | 99.2 ± 2.7 | 82.2 ± 9.0 | 82.1 ± 9.6 | +17.1 [11.0, 23.1] |
| 0.20 m | 94.5 ± 10.0 | 78.2 ± 6.7 | 77.7 ± 6.5 | +16.8 [10.7, 22.9] |

With noisy positions, EchoSpline leads on 11 of 12 seeds. On [seed 107][exception], WM-P scores 72.7% and EchoSpline scores 66.0%. Position noise changes both the spline initialisation and WM-P patch correction.

[Per-seed CSV](validation/paired-wall-map-20261216.csv) · [Reproduce this comparison](docs/guide.md#reproduce-the-paired-comparison)

</details>

Both seed sets are reproducible simulations. Overlap with historical training or development scenes has not been ruled out.

## Mapping while estimating vehicle positions

Why is simultaneous localisation and mapping (SLAM) harder? Even with one known starting point, rotating or reflecting the entire scene around it preserves all pairwise distances. Each method starts with vehicle 1’s position, inter-vehicle ranges and echoes. The extra information differs.

| SLAM method | Additional information |
| --- | --- |
| [Geometry only](drf/geometry-slam.mjs) | Range geometry learned from static scenes. Supported upper-wall configurations also receive ranges to two fixed access points. |
| [Drive](drf/drive-slam.mjs) | Heading at first motion, then signed speed and yaw rate. No access points. |
| [Drive + survey](drf/drive-sensors.mjs) | The same drive sensors plus one initial position measurement for each remaining vehicle, with 0.30 m standard deviation per axis. |
| [Motion prior](drf/echo-comparison.mjs) | A model trained on vehicle trajectories. No access points, heading or odometry. |

In the [Drive comparison][drive], inspect **Position RMSE** at the selected snapshot and **Trajectory RMSE** over all snapshots so far. Both use the original world coordinates in metres, without aligning the estimated trajectory to the true one.

[All methods and inputs](docs/guide.md#choose-the-inputs) · [Metric definitions](docs/guide.md#read-the-map-and-metrics) · [Numerical tests](tests/drf/)

## Run locally

The repository includes the offline bundle. Open `drf.html` from a local checkout, or serve the same files as GitHub Pages with Node.js, npm and Python 3.

```sh
git clone --depth 1 https://github.com/JaebokLee94/corridor-mapper.git
cd corridor-mapper
npm run build:pages
python3 -m http.server 8871 --bind 127.0.0.1 --directory _site
```

Open [EchoMap on localhost](http://127.0.0.1:8871/drf.html). See the [developer guide](docs/guide.md#reproduce-locally) for tests, offline builds and background computation.

## Research and reproducibility

**Share experiment** copies the settings. To keep the results, download the comparison JSON and record the Git commit. The simulator models path lengths and measurement noise. Performance on physical vehicles remains unverified.

Found a scene where the map breaks? [Report the seed and first unexpected snapshot](https://github.com/JaebokLee94/corridor-mapper/issues/new). If you use EchoMap in a study, [cite the software](CITATION.cff).

## References

[1] H. Jung, S. Zhang, H. Park and S. Kim, “[From Echoes to Maps: Collaborative Learning of Unstructured Spaces with Multipaths and Graph Neural Network](https://doi.org/10.1109/ICASSP55912.2026.11463412),” *Proc. IEEE ICASSP*, 2026, pp. 22112–22116. [Abstract](https://elib.dlr.de/222961/) · [Implementation and evaluation differences](docs/guide.md#range-noise-and-map-coverage)

**Jaebok Lee** · Wireless Systems Laboratory, Hanyang University<br>
[CC BY-NC-ND 4.0](LICENSE) · [Tests and deployment](https://github.com/JaebokLee94/corridor-mapper/actions/workflows/pages.yml)

[mapping]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A42%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22wmp%22%2C%22computeDevice%22%3A%22cpu%22%7D
[drive]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A42%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22drive-slam-survey%22%2C%22computeDevice%22%3A%22cpu%22%2C%22leftMethod%22%3A%22drive-slam%22%7D
[selection]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A42%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22pair-extra-trees%22%2C%22computeDevice%22%3A%22cpu%22%2C%22leftMethod%22%3A%22vehicle-adaptive%22%7D
[showcase]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A104%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0.2%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22wmp%22%2C%22computeDevice%22%3A%22cpu%22%7D
[exception]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A107%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0.2%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22wmp%22%2C%22computeDevice%22%3A%22cpu%22%7D
