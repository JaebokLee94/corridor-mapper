<p align="center">
  <a href="https://jaeboklee94.github.io/corridor-mapper/drf.html">
    <img src="assets/echomap-cover.png" width="480" alt="EchoMap · Wall mapping and cooperative SLAM. A radio signal reflects off a curved wall between two vehicles. Open the simulator.">
  </a>
</p>

<div align="center">

[**Open the simulator**](https://jaeboklee94.github.io/corridor-mapper/drf.html) &nbsp; · &nbsp; [Try an experiment](#try-an-experiment) &nbsp; · &nbsp; [Methods and metrics](docs/guide.md) &nbsp; · &nbsp; [Run locally](#run-locally)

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

**Map F₁** counts the entire wall, including sections the vehicles have yet to observe. The tolerance is 0.4 m. For simultaneous localization and mapping (SLAM), check **Position RMSE** and **Trajectory RMSE** alongside the wall score. The methods can use different sensors even when they share a scene.

[Explore all methods and their inputs](docs/guide.md#choose-the-inputs) · [Read the scoring rules](docs/guide.md#read-the-map-and-metrics) · [Inspect the tests](tests/drf/)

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
