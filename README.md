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
  <a href="assets/echomap-replay.webp">
    <picture>
      <source media="(prefers-reduced-motion: reduce)" srcset="assets/echomap-snapshot.png">
      <img src="assets/echomap-replay.webp" width="480" alt="Ten vehicles move past a 100 m wall. Blue range ellipses shift as the green EchoSpline estimate grows from the left and follows the dashed white simulated wall. Open the full-size replay.">
    </picture>
  </a>
</p>

[**Open this scene**][mapping] and press **Run comparison**. At snapshot 40, the green curve leaves the dashed wall near the middle of the map. Drag the slider to 60 to see what the next 20 snapshots change. [View snapshot 40](assets/echomap-snapshot.png)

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
2. **Fit the curve.** Initialize a cubic B-spline with 2 m knot spacing. Predict reflected path lengths on the curve, [match returns to predictions](drf/partial-range-assignment.mjs) and refine the coefficients. Each return can match at most one prediction.
3. **Keep gaps visible.** [Report the fit](drf/echospline.mjs#L453-L465) only within 2 m horizontally of an estimated contact. A gap can mean that the vehicles have seen too little of the wall to reconstruct it.

[WM-P](drf/pspt.mjs) tracks local wall patches. Switching interpolation on and off reveals how much of its map comes from joining those patches.

## Paired simulation results

Each row averages **Map F₁ at snapshot 100** over the same 12 seeds (101–112). Ten vehicles move along a 100 m upper wall on randomized routes. Both methods receive the same reported positions and reflected ranges in each run. The range noise standard deviation is 0.40 m.

| Position noise per axis (SD) | EchoSpline | WM-P patches | WM-P with extended centre spline |
| ---: | ---: | ---: | ---: |
| 0.00 m | 99.2% | 82.2% | 82.1% |
| 0.20 m | 94.5% | 78.2% | 77.7% |

**How to read the score.** Precision measures the fraction of estimated length within 0.4 m of the true wall. Recall measures the fraction of the entire wall within 0.4 m of the estimate, including sections that produced no echoes. Map F₁ is their harmonic mean. In [snapshot 20 of the replay](docs/guide.md#reproduce-the-illustrated-run), EchoSpline has 100% precision but covers only 29.4% of the wall, giving 45.5% F₁.

Enabling position noise also changes the spline initialization and WM-P patch correction. The difference between rows includes both effects. These seeds may overlap with earlier development sets.

**Where the ranking changes.** At snapshot 100 of [seed 107 with 0.20 m position noise][exception], WM-P reaches 72.7% with interpolation and EchoSpline reaches 66.0%.

<p align="center">
  <a href="assets/wall-comparison.png">
    <img src="assets/wall-comparison.png" width="480" alt="Seed 107 at snapshot 100. The dashed line is the true wall. EchoSpline bends away from it at the right end, while WM-P stops near x = 84 m.">
  </a>
</p>

Near the right edge, EchoSpline bends below the true wall while WM-P leaves the region beyond $x \approx 84$ m unmapped. [Follow the scores over all 100 snapshots](docs/guide.md#score-history-for-seed-107) or open **Map layers** and toggle **WM-P interpolation** in the simulator to inspect the underlying patches.

[Per-seed CSV](validation/paired-wall-map-20261216.csv) · [Reproduce the comparison](docs/guide.md#reproduce-the-paired-comparison) · [Scoring implementation](drf/pspt-evaluate.mjs#L82-L104)

## Mapping while estimating vehicle positions

Why is simultaneous localization and mapping (SLAM) harder? Even with one known starting point, rotating or reflecting the entire scene around it preserves all pairwise distances. Each method starts with vehicle 1’s position, inter-vehicle ranges and echoes. The extra information differs.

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

**Jaebok Lee** · Wireless Systems Laboratory, Hanyang University<br>
[CC BY-NC-ND 4.0](LICENSE) · [Tests and deployment](https://github.com/JaebokLee94/corridor-mapper/actions/workflows/pages.yml)

[mapping]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A42%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22wmp%22%2C%22computeDevice%22%3A%22cpu%22%7D
[drive]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A42%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22drive-slam-survey%22%2C%22computeDevice%22%3A%22cpu%22%2C%22leftMethod%22%3A%22drive-slam%22%7D
[selection]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A42%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22pair-extra-trees%22%2C%22computeDevice%22%3A%22cpu%22%2C%22leftMethod%22%3A%22vehicle-adaptive%22%7D
[exception]: https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A107%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0.2%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22wmp%22%2C%22computeDevice%22%3A%22cpu%22%7D
