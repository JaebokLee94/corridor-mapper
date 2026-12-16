# EchoMap experiment guide

[Project overview](../README.md) · [Open the simulator](https://jaeboklee94.github.io/corridor-mapper/drf.html) · [Scoring](#read-the-map-and-metrics) · [Local setup](#reproduce-locally)

## From one echo to a wall

A transmitter at $p_i$ sends a signal that reflects from a point $s$ and reaches a receiver at $p_j$. The ideal path length is

$$d = \lVert s-p_i\rVert_2 + \lVert s-p_j\rVert_2.$$

For a fixed pair, every point on the same ellipse gives the same path length. The receiver knows the vehicle pair and gets a set of noisy path lengths. It has to infer where each echo came from. More than one wall can explain the data, especially when the vehicles travel along a line.

The two maps share a simulated scene. At snapshot $t$, each method can use only the measurements it receives through $t$. The [simulator](../drf/scenario.mjs) uses the true geometry to generate measurements. The [evaluator](../drf/pspt-evaluate.mjs) uses it to score the result. Toggling a ground-truth layer changes the display only.

## Choose the inputs

Both menus let you choose a method. The public site starts with **EchoSpline** on the left and **WM-P** on the right. A new visit loads seed **42** with 10 vehicles on GitHub Pages and 3 on localhost. A shared link can specify a different fleet.

The default scene has a 100 m upper wall, random routes with **Strong** speed variation, 100 snapshots and specular reflections. Position and range noise have standard deviations of 0 m and 0.40 m, respectively. The simulator merges nearby returns at a resolution of 0.6 m. You can change the seed, wall geometry, scattering, noise, fleet size (2–10) and duration (1–120 snapshots). Some methods require a particular scene.

### When vehicles report their positions

| Method | How it builds the map |
| --- | --- |
| [EchoSpline](../drf/echospline.mjs) | Estimates wall contacts and tangents from multiple echoes, then refines a cubic B-spline against the measured path lengths. |
| [WM-P](../drf/upper-wmp.mjs) | Tracks local patches and weighs competing reflection hypotheses. The default upper-wall configuration uses a learned patch correction. |
| [GAT + GPR](../drf/temporal-gat.mjs) | A graph attention network estimates reflection points. Gaussian process regression fits a wall to those points. |
| [GAT + GPR (Range Fit)](../drf/gat-gpr.mjs) | Uses measured ranges to refine local reflection geometry before fitting the wall. |
| [EchoSpline-CNN](../drf/echospline-cnn.mjs) | Uses a convolutional model to correct wall height in regions with measurement support. |
| [EchoSpline-Adaptive](../drf/echo-vehicle-selection/schedule.mjs) | On an upper wall with ten vehicles, uses their position reports and earlier returns to choose five vehicles before ranging. The spline uses the ten links between them. |
| [EchoSpline-ExtraTrees](../drf/echo-pair-selection/) | Ranks pairs after acquisition every ten snapshots and passes up to ten selected pairs to the spline. |

With ten vehicles there are 45 possible pairs. Adaptive and ExtraTrees limit the links entering the fit. The simulator still generates the full measurement set, so this experiment cannot establish a reduction in radio traffic.

On the default random upper wall with three or ten vehicles, [EchoSpline's current settings](../drf/known-spline.mjs) use a 2 m knot spacing and 2 m support reach. The initializer compares returns from the same pair up to eight snapshots apart. It falls back to a 12 m spatial fit when contacts are sparse. Other configurations can retain both mirror solutions. The version menu also offers earlier initializers for replay.

### When vehicles estimate their positions

All four SLAM options receive V1's starting position, direct distances between vehicles and reflected path lengths labelled by vehicle pair. They estimate later positions. The **Position** noise setting applies to methods that receive position reports at each snapshot. It does not set the noise of the Drive survey.

| SLAM option | Additional information |
| --- | --- |
| [Geometry only](../drf/geometry-slam.mjs) | Learns range geometry from static one-wall layouts. In supported scenes two fixed access points (APs) also supply ranges. Two-wall scenes lie outside its training distribution. |
| [Drive](../drf/drive-slam.mjs) | Each vehicle reports its heading on first motion, then uses signed speed and yaw rate. Requires all pair distances at the first snapshot. No APs. |
| [Drive + survey](../drf/drive-sensors.mjs) | Adds one measurement of each remaining vehicle's starting position, with a standard deviation of 0.3 m per axis. No APs. |
| [Motion prior](../drf/echo-comparison.mjs) | Uses a model trained on vehicle trajectories, without APs or drive sensors. Performance can change with the driving pattern. |

**Geometry only** uses both APs automatically on **Upper wall · random** and **Upper wall · straight route** with 3 or 10 vehicles and exactly 100 snapshots. The [APs](../drf/ap-ranges.mjs) at (−15, 10) m and (−15, −30) m each supply one direct range per vehicle per snapshot. Vehicles are known to stay on the side $x \geq -15$ m. The APs supply no wall echoes.

**Drive** and **Drive + survey** use a 0.5 s interval from snapshot 2 onward. The simulated standard deviations are 0.3° for the first heading, 0.06 m/s for signed speed and 0.002 rad/s for yaw rate. Neither method receives the planned route or later vehicle coordinates.

With just one known starting point, distances alone leave global rotation and reflection unresolved. Check the [sensor inputs](../drf/slam-measurements.mjs) before comparing results. An improvement can come from additional measurements or a learned motion prior.

## Read the map and metrics

In the two-map view, the left estimate is blue and the right estimate is orange. The dashed wall is the simulation reference. Dotted segments indicate interpolation. When vehicles cluster, the map keeps their markers and omits labels that would overlap. Open **Map layers** to inspect held and rejected patches.

The two workers can finish snapshots at different times. The note above the scores lists both snapshot numbers while they differ. For a paired comparison, wait for both methods to finish and move the slider to a common snapshot. The timers include evaluation and waiting. Check the CPU or WebGPU labels and select the same computation device before comparing times.

- **Map F₁** is the harmonic mean of map precision and whole-wall recall. Precision measures the fraction of estimated length within 0.4 m of the true wall, after clipping to the wall's horizontal extent. Recall measures the fraction of all true-wall samples within 0.4 m of the estimate, including unobserved sections. An empty estimate scores zero against a nonempty wall. This score cannot establish whether a passage is open.
- **Position RMSE** takes the square root of the mean squared 2D position error across all vehicles at the displayed snapshot. **Trajectory RMSE** averages those squared errors across all vehicles and all snapshots up to that point before taking the square root. Both use metres in the simulator's original coordinates, without post-hoc alignment.
- **Centre precision** counts the fraction of supported centres within 0.4 m of a true wall. It is undefined for an empty estimate. **Observed recall** uses only wall samples within 1 m of a generated reflection point so far and tests their proximity to supported patches at 0.4 m. **Raw surface F₁** combines sampled-patch precision with observed recall.
- **First support** evaluates each centre when the method first accepts it. A later correction cannot erase that error. P95 distance and off-wall centres describe supported-centre errors. Historical threshold studies use a separate grouped-fragment loss.
- **Mean residual density** is measured in m⁻². **Field contrast** is a dimensionless index. A bright region can suggest a wall, but it can also arise from ambiguous geometry.

A dashed line marks evaluation truth. Dotted spans indicate interpolation. For WM-P, switch off **WM-P interpolation** to inspect the supported patches alone. For Geometry and Drive SLAM, [bounded interpolated spans](../drf/slam-wall-continuity.mjs) count towards Map F₁ and stay out of pose tracking.

## Reproduce the illustrated run

Open [the example in the README](../README.md#watch-a-wall-take-shape) and choose **Open this scene**. The illustration uses the CPU version of EchoSpline at [commit 0241c07](https://github.com/JaebokLee94/corridor-mapper/commit/0241c0780b5d9c4be52674730a1258ec62e85e2d), Node.js 26.7.0, seed 42 and the public scene settings above. The animation shows every second snapshot from 2 through 100. The static image shows snapshot 100. Both redraw the simulated data with equal scales in metres. Ellipses show the current ranges and the vehicle tracks show the history so far.

| Snapshot | Map precision | Whole-wall recall | Map F₁ |
| ---: | ---: | ---: | ---: |
| 20 | 100.0% | 29.4% | 45.5% |
| 40 | 89.3% | 55.1% | 68.2% |
| 60 | 92.6% | 92.8% | 92.7% |
| 80 | 99.1% | 99.0% | 99.0% |
| 100 | 100.0% | 100.0% | 100.0% |

At snapshot 20, the short estimated section falls entirely within tolerance, but most of the wall is still missing. The final score means the sampled geometry falls within the 0.4 m tolerance for this single scene. It allows nonzero errors. Use a multi-seed sweep to study performance across scenes.

## Reproduce the paired comparison

The [24 rows](../validation/paired-wall-map-20261216.csv) record the last snapshot of 12 simulated scenes under each of two position noise settings. Use Node.js 26.7.0 on CPU and the code at [f577eb2](https://github.com/JaebokLee94/corridor-mapper/commit/f577eb20c078b39f73f0b5fda4fdbf0b2b127e8a). From the repository root, run the following command. It writes CSV to standard output.

```sh
node --input-type=module <<'JS'
import { simulatorPageSettings } from './drf/experiment-settings.mjs'
import { runExperiment } from './drf/sweep.mjs'

const scene = {
  vehicles: 10, snapshots: 100, wallSide: 'upper', route: 'free',
  speedProfile: 'variable', roughness: 0, lambda0: 0, resolution: 0.6,
  sigmaD: 0.4, splineInitializer: 'spatial-tangent-20261204',
  rightMethod: 'wmp', computeDevice: 'cpu'
}
console.log('seed,position_sd_m,echospline_f1,wmp_patches_f1,wmp_extended_centre_f1')
for (const sigmaP of [0, 0.2]) {
  for (let seed = 101; seed <= 112; seed++) {
    const input = simulatorPageSettings({ ...scene, seed, sigmaP })
    const { methods, final } = await runExperiment(input)
    const fit = methods.echoSpline.summary
    const patches = methods.guarded.summary
    const scores = [fit.rawMapF1, patches.rawMapF1, patches.checkedCentreMapF1]
    if (final.t !== 100 || !scores.every(Number.isFinite)) throw Error('Incomplete run')
    console.log([seed, sigmaP, ...scores].join(','))
  }
}
JS
```

**Aggregation.** Each [paired run](../drf/sweep.mjs) generates one measurement sequence for both methods. The two WM-P columns score the same patch estimates before and after **Extended centre spline** interpolation. Each score is a fraction between 0 and 1. Average the 12 final scores in each column within each position setting, then multiply by 100. Each seed has equal weight. No snapshots or vehicle pairs are counted as independent trials.

**Scope.** Both methods receive reported vehicle positions. Range noise has a standard deviation of 0.40 m. The simulator merges nearby returns at 0.60 m resolution. The exact-position configuration enables the upper-wall tangent fit for EchoSpline and a learned patch correction for WM-P. At 0.20 m position noise per axis, [the simulator selects different settings](../drf/experiment-settings.mjs#L201-L217) for both. Differences between rows therefore include the change in estimator settings. The seeds serve as reproducible examples and may overlap with earlier development sets.

### Score history for seed 104

[Run the illustrated comparison](https://jaeboklee94.github.io/corridor-mapper/drf.html?interpolation=checked#v1=%7B%22seed%22%3A104%2C%22vehicles%22%3A10%2C%22snapshots%22%3A100%2C%22wallSide%22%3A%22upper%22%2C%22route%22%3A%22free%22%2C%22speedProfile%22%3A%22variable%22%2C%22roughness%22%3A0%2C%22lambda0%22%3A0%2C%22resolution%22%3A0.6%2C%22sigmaD%22%3A0.4%2C%22sigmaP%22%3A0.2%2C%22splineInitializer%22%3A%22spatial-tangent-20261204%22%2C%22rightMethod%22%3A%22wmp%22%2C%22computeDevice%22%3A%22cpu%22%7D) with position SD 0.20 m per axis, range SD 0.40 m and **Extended centre spline** for WM-P. Both curves show the map available at each snapshot, scored against the entire wall.

<p align="center">
  <a href="../assets/score-history-104.png">
    <img src="../assets/score-history-104.png" width="480" alt="Seed 104. WM-P leads at snapshot 70. EchoSpline overtakes it at snapshot 75 and ends at 100.0% Map F₁ versus 76.4% for WM-P.">
  </a>
</p>

At snapshot 70, WM-P leads 74.2% to 66.0%. EchoSpline moves ahead at snapshot 75. It first reaches 100% at snapshot 87, dips below that threshold, then scores 100% from snapshot 94 onwards. The [final map](../README.md#a-bend-recovered-from-noisy-positions) illustrates a particularly strong run. The position-noise table includes all 12 runs, including seed 107 where WM-P finishes ahead.

## Range noise and map coverage

The [range-noise study](../validation/paired-map-420001-420012.csv) uses 12 fixed seeds (420001–420012), separate from the position study. We fixed the range before scoring and used every seed. We cannot verify disjointness from every historical training or tuning set. These comparisons are exploratory.

Each simulated scene has 10 vehicles, 45 possible pairs, exact reported positions, a 100 m upper wall, random routes, variable speeds, specular echoes and 0.60 m return resolution. All methods see the same measurement sequence within each condition. For snapshot $t$, [the CPU script](../tools/paired-map.mjs) replays only snapshots 1 through $t$. The evaluator then scores the resulting wall. Each cell gives mean ± sample SD of Map F₁ (%) over 12 seeds at 0.4 m tolerance.

| Range SD | Snapshot | EchoSpline | WM-P with spline | GAT + GPR |
| ---: | ---: | ---: | ---: | ---: |
| 0.40 m | 25 | 57.1 ± 8.0 | 37.6 ± 6.6 | 47.5 ± 5.5 |
| | 50 | 81.4 ± 7.4 | 64.1 ± 7.5 | 73.3 ± 10.7 |
| | 100 | 99.2 ± 1.3 | 85.8 ± 7.8 | 90.2 ± 6.0 |
| 0.80 m | 25 | 45.0 ± 8.3 | 34.1 ± 5.0 | 12.5 ± 6.6 |
| | 50 | 63.2 ± 11.9 | 58.8 ± 7.4 | 12.4 ± 8.3 |
| | 100 | 93.7 ± 11.1 | 75.0 ± 8.7 | 10.3 ± 12.4 |

**Baseline provenance.** [Jung et al., ICASSP 2026](https://doi.org/10.1109/ICASSP55912.2026.11463412) describe graph-based reflection-point estimation. EchoMap implements its own GAT + GPR baseline and scores it against the full simulated wall. The values above come from this repository. At 0.40 m the [temporal model](../drf/echo-comparison.mjs#L340-L348) was fine-tuned on 96 simulated seeds, with GPR settings selected on a separate 24. At 0.80 m the [model selection logic](../drf/echo-comparison.mjs#L649-L662) uses a different GAT model. The [simulator settings](../drf/experiment-settings.mjs#L201-L217) also change the EchoSpline fit and WM-P patch processing. A controlled noise ablation would require keeping each estimator fixed.

### Scoring tolerance and paired tests

Re-scoring each final map at three tolerances leaves the estimate unchanged. The entries are mean Map F₁ (%) at snapshot 100. At the default tolerance, 7 of 12 EchoSpline runs reach 100% with range SD 0.40 m, compared with 3 of 12 at 0.80 m.

| Range SD | Tolerance | EchoSpline | WM-P with spline | GAT + GPR |
| ---: | ---: | ---: | ---: | ---: |
| 0.40 m | 0.20 m | 97.82 | 74.51 | 68.58 |
| | 0.40 m | 99.24 | 85.83 | 90.20 |
| | 1.00 m | 99.83 | 91.90 | 99.42 |
| 0.80 m | 0.20 m | 86.95 | 55.98 | 4.68 |
| | 0.40 m | 93.70 | 74.98 | 10.33 |
| | 1.00 m | 97.01 | 89.74 | 40.57 |

For each seed we subtract the WM-P **Extended centre spline** score from EchoSpline’s score at snapshot 100 and 0.4 m tolerance. The [statistics script](../tools/paired-map-stats.mjs) computes a pointwise 95% interval for the mean paired difference in percentage points using $\bar d \pm 2.201 s_d/\sqrt{12}$. It enumerates all sign assignments for a two-sided Wilcoxon signed-rank test and applies Holm correction to the two conditions within each study.

| Study | SD | EchoSpline wins | Difference [95% CI] | W | Raw p | Holm p |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Range | 0.40 m | 12/12 | +13.4 [8.6, 18.3] | 0 | 0.00049 | 0.00098 |
| Range | 0.80 m | 11/12 | +18.7 [9.6, 27.9] | 6 | 0.00684 | 0.00684 |
| Position | 0.00 m | 12/12 | +17.1 [11.0, 23.1] | 0 | 0.00049 | 0.00098 |
| Position | 0.20 m | 11/12 | +16.8 [10.7, 22.9] | 2 | 0.00146 | 0.00146 |

The t intervals assume independent, approximately normal paired differences. The signed-rank test assumes symmetry under the null. Twelve seeds, ceiling effects and occasional large errors limit these assumptions. We reuse seeds across settings and do not pool snapshots, tolerances or conditions as independent trials.

To regenerate the range study and recompute both sets of statistics, run these commands from the repository root with Node.js 26.7.0 on CPU. The first writes a new CSV, the last reads both committed CSVs. Record the commit, runtime and platform when comparing results.

```sh
node tools/paired-map.mjs > paired-replay.csv
diff -u validation/paired-map-420001-420012.csv paired-replay.csv
node tools/paired-map-stats.mjs
```

## Run and share an experiment

- **Run comparison** starts the current settings. **New map & run** draws a new seed and new wall geometry. To compare methods, keep the scene fixed and use the two menus above the maps.
- Use the slider or arrow keys to inspect completed snapshots. Press Space outside an input to replay. The default **Equal metres** gives both axes the same scale. **Fill panel** stretches the axes independently.
- Sweeps vary range noise, roughness and seed. The error bars show one sample standard deviation across seeds. Undefined precision stays missing.
- **Share experiment** creates a settings link. Opening it starts from the current software revision. Save the comparison JSON for measurements, truth, protocol and results. CSV exports give per-method metrics as fractions. PNG exports capture the selected measurement field at 300 dpi.

Older links can select a replacement method. The retired echo-only SLAM choice maps to SLAM with direct pair ranges, and the Ridge and GBDT pair selectors map to ExtraTrees. Keep the original JSON and commit for historical comparisons.

## Reproduce locally

Start with [drf.html](../drf.html) and [drf/](../drf/). Build scripts live in [tools/](../tools/). Run `npm run build:latex` after editing a formula, before bundling. The earlier SURF and TSRI experiments are in [legacy/](../legacy/), where `npm run build` rebuilds SURF. The current site still uses its shared map, export and wall metric helpers.

The [CI workflow](../.github/workflows/tests.yml) uses Node.js 26.7.0. After cloning the repository, install the pinned dependencies to rebuild the offline bundle and run the full checks.

```sh
npm ci
npm run build:drf-offline
PSPT_FULL_PARITY=1 npm test
npm run build:pages
python3 -m http.server 8871 --bind 127.0.0.1 --directory _site
```

Open [the local simulator](http://127.0.0.1:8871/drf.html). Rebuild the bundle after changing runtime sources if you open `drf.html` directly from disk. The [Pages build](../tools/build-pages.mjs) includes only the current simulator and its dependencies.

The tests cover analytic geometry, likelihoods, causal processing, exclusion of ground truth, paired sweeps, exports and bundle integrity. CI runs the full suite on macOS and the current DRF tests on Linux because historical SURF hash fixtures are platform-sensitive. Passing these tests does not establish physical sensor accuracy.

### Compute independently of the browser

```sh
npm run start:compute -- --port 9174 --workers 4
```

Open [the local Node service](http://127.0.0.1:9174/drf.html?compute=server). The `?compute=server` parameter selects background computation. Without it the tab uses browser workers. GitHub Pages and the offline file also use browser workers.

The loopback service accepts one comparison or sweep group at a time and can run four independent sweep experiments in parallel with the command above. Closing the tab leaves active work running. Reopen the service and select **Run comparison** or **Run sweep** to reconnect. It retains at most two completed jobs for up to 24 hours, with a 512 MiB message limit per job. Jobs do not resume after a server restart.

For a timing comparison, use the same normalized input, machine and runtime. The benchmark measures computation separately from numerical verification.

```sh
npm run bench:drf -- --input experiment-input.json --output after.json
```

## Earlier studies and implementation notes

The [threshold protocol](THRESHOLD_PROTOCOL.md), [tuning record](../validation/threshold-tuning-20261020.json), [PSPT study](PSPT_VALIDATION.md), [field method](DRF_METHOD.md) and [field validation](DRF_VALIDATION.md) document earlier experiments. Their generators, thresholds and training sets differ from the current simulator. The raw 200-scene tuning archive is outside this repository.

### Historical WM-F calibration

For three vehicles, WM-F used a threshold of 28 selected on 120 opening and branch scenes and tested on 120 separate scenes. The original operating points in the following table come from **exploratory tuning on 200 synthetic scenes**, not an independent test. They maximise observed-wall recall subject to empirical mean grouped-fragment FP ≤ 1% in that tuning set.

| Tuning-only result | WM-P | WM-F |
|:--|--:|--:|
| Mean grouped-fragment FP | 0.992% | 0.792% |
| Mean observed-wall recall | 58.70% | 2.57% |
| Scenes with an empty estimate | 0% | 43.5% |

These values describe the archived Python tuning run. They used 3 vehicles, position SD 0 m, range SD 0.1 m, 120 snapshots and the earlier trajectory. Neither method simultaneously met the empirical FP ≤ 1% and recall ≥ 60% targets. Neither has an LTT-certified error bound. WM-F's low coverage at this threshold is part of the result.

The original 54-scene set was initially used for evaluation and later reused for development. Its old results must not be advertised as held-out evidence for the current method. It used 3 vehicles and position SD 0.1 m. Localhost defaults to 3 vehicles and the public site to 10. The tuning distribution differs from the current generator even at 3 vehicles.

<details>
<summary>WM-P interpolation and older replay modes</summary>

The default is **Extended centre spline**. The menu also offers **Extended linear**. Earlier links can request Gap Hermite, Linear or Centre spline.

In the legacy Gap Hermite mode, across short gaps the curve matches the local tangent at each accepted fragment endpoint if they describe one bend. If fitting those tangents would reverse curvature inside the gap, the map retains the straight chord. Both methods join unambiguous, aligned endpoints up to the nominal length of the shorter fragment. For larger gaps, both Gap Hermite and Linear also accept a unique chord when its two tangents meet the same 15° alignment limit and measured ranges repeatedly support every metre of the gap. Each bin requires at least four vehicle pairs, a 75% range-match rate and a 50 percentage-point lead over both displaced-range hypotheses in three distinct snapshots. Both modes retain the straight chord in those larger gaps because the measurement check verifies that geometry. The optional Extended linear view can also join exposed endpoints within four shorter fragment lengths and 45°, skipping occupied or ambiguous gaps. It can bridge real openings. Its extra links are evaluated separately. A dotted line marks the inferred gap. Map recall includes this line, while observed recall uses the supported fragments alone.

**Centre spline** reconstructs a wall through the estimated centres and tangents of supported fragments in the current snapshot. On either side it keeps only reciprocal, uniquely nearest centres when both tangents and their connecting direction agree within 15°. Centres beyond 4 m qualify only if the same pair already has a unique exposed endpoint gap confirmed against past measured ranges. The exception changes association, not the interpolating cubic. Each cubic replaces the two inward halves. The free ends and isolated fragments keep their original geometry. No true walls, future observations or known branch labels enter the reconstruction. Collinear openings can be crossed. Explicit legacy links can reproduce this mode. Centre spline reports total map length and total off-wall length. The gap modes report only added lengths. All modes use the same observed-wall mask and 0.4 m tolerance for map recall.

**Extended centre spline** starts from Centre spline. For a unique pair of unused tips, it checks the centre-to-tip, gap and tip-to-centre sections of the cubic against past measured vehicle poses and ranges. Each section is divided into cells no longer than 0.5 m. Four or more distinct vehicle pairs in a snapshot must meet the existing 75% hit and 50 percentage-point control-margin criteria. Every cell needs three successful snapshots, with no cell padding. If the entire cubic is unsupported, only a separately checked tip-to-tip cubic can be added, keeping both existing half-fragments. Unsupported gaps remain open. The table and history compare total reconstructed geometry with raw fragments at the same time. If several eligible tips already belong to the same chain, only its nearer free end can be considered. All farther rivals must use already linked sides. For this exception, the existing half-fragments are preserved. Every gap cell of at most 0.5 m needs three distinct matching snapshots (at least 3 pairs each, 4 in at least two of those snapshots, 12 pairs counted across the three). Every cell of at most 1 m independently needs the original 4-pair/3-snapshot check. Distinct branches and cycles are excluded from this exception. With three vehicles there are only three distinct pairs per snapshot: the four-pair extension checks cannot pass, but the ordinary short centre links still apply.

</details>

### Archived commit references

The original reports keep the IDs recorded when each experiment ran. These commits have identical file trees in the current history. Use a full clone for the two legacy scripts that read earlier sources with `git show`.

| Recorded ID | Current commit | Reference |
| --- | --- | --- |
| `5b03dc7` | [`1b3f9bf`](https://github.com/JaebokLee94/corridor-mapper/commit/1b3f9bf5de01b81e09ff68925fc2299055e2ddc9) | Original scene |
| `e7e55a4` | [`bb6f0a3`](https://github.com/JaebokLee94/corridor-mapper/commit/bb6f0a31486501e77c39053b51b0a56c4a153c14) | Reflection model |
| `751f34e` | [`071f514`](https://github.com/JaebokLee94/corridor-mapper/commit/071f5146c4626d36909f094c9497cc9338b9c8fd) | Protected sources |
| `7ab64cf` | [`dfd6cb2`](https://github.com/JaebokLee94/corridor-mapper/commit/dfd6cb2729aa5189d0f6adc14f4e48ac8fdd0667) | 160-run archive |
| `1d73fb3` | [`ed771e3`](https://github.com/JaebokLee94/corridor-mapper/commit/ed771e3678f3d15e6ae2c1b9a7d6fc99bea2587b) | Development hashes |
