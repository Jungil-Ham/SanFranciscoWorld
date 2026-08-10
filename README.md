<div align="center">

# San Francisco World<br><sub>Leveraging Structural Regularities of Slope for 3-DoF Visual Compass</sub>

**Jungil Ham**<sup>1</sup> &nbsp;·&nbsp; Minji Kim<sup>1</sup> &nbsp;·&nbsp; Suyoung Kang<sup>2</sup> &nbsp;·&nbsp; Kyungdon Joo<sup>3</sup> &nbsp;·&nbsp; Haoang Li<sup>4</sup> &nbsp;·&nbsp; Pyojin Kim<sup>1†</sup>

<sup>1</sup>GIST &nbsp; <sup>2</sup>UMass Amherst &nbsp; <sup>3</sup>UNIST &nbsp; <sup>4</sup>HKUST

**IEEE Robotics and Automation Letters (RA-L), vol. 10, no. 1, pp. 382–389, 2025**

[![Project Page](https://img.shields.io/badge/Project-Page-brightgreen)](https://sanfranciscoworld.github.io/)
[![Paper](https://img.shields.io/badge/IEEE-RA--L%202025-00629B)](https://doi.org/10.1109/LRA.2024.3504315)
[![PDF](https://img.shields.io/badge/PDF-Free-red)](https://sanfranciscoworld.github.io/static/paper.pdf)
[![Video](https://img.shields.io/badge/YouTube-Video-FF0000)](https://youtu.be/vXUFc_kgDqs)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2023b-orange)](https://www.mathworks.com/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

</div>

![SFW pipeline](docs/pipeline.png)

> **TL;DR** — Manhattan-world methods assume everything meets at right angles, so they break
> on staircases and hillside streets. SFW adds four *sloping* directions that share one
> inclination angle, which is enough to recover absolute camera rotation from **a single line
> and a single plane** — with no drift and no initialization. Code, and the first RGB-D
> dataset recorded in such an environment, are released here.

MATLAB implementation of the **San Francisco world (SFW)** model — a structural model
for environments with slopes (staircases, ramps, hillside streets) that generalizes the
Manhattan world while staying far more compact than the mixture-of-Manhattan-worlds
model. On top of it we build a **drift-free 3-DoF visual compass** that tracks camera
rotation from **a single line and a single plane** — the theoretical minimal sampling
for 3-DoF rotation estimation.

---

## 1. What SFW is

An SFW frame consists of

* **1 vertical dominant direction (VDD)**,
* **2 horizontal dominant directions (HDDs)**, and
* **4 sloping dominant directions (SDDs)** that share one common inclination angle.

Because the four SDDs share a single inclination, the whole frame is recovered from very
few primitives. We estimate dominant directions / vanishing points by aggregating sloping
line normals on the Gaussian sphere, then track rotation without accumulating drift as long
as at least one plane and one line parallel to the SFW axes stay visible. This enables
**3D inter-floor navigation** instead of the 2D intra-floor navigation that Manhattan-world
methods are limited to.

![SFW results](docs/result.png)

## 2. Prerequisites

* MATLAB **R2023b** (tested), Windows 11 64-bit
* No toolbox beyond base MATLAB is required; LSD, progress bar and stabbing utilities are
  vendored under [`addon/`](addon), [`MatlabProgressBar/`](MatlabProgressBar) and
  [`Interval_Stabbing/`](Interval_Stabbing).

## 3. Quick start

```matlab
% 1. Download a sequence from the table in §4 and unzip it into SFDetection/
% 2. Run from *inside* SF_core (the scripts use ../ relative paths):
cd SF_core
main_script_STSC_ARkit        % 3-DoF rotation tracking on the GIST-SFW dataset
main_script_STSC_SFDetection  % SFW / dominant-direction detection only
```

Set `toVisualize = 1` to draw the per-frame state, and `toSave = 1` to dump the estimated
trajectories. `expCase` at the top of each script selects the sequence.

Rotation error is reported as the geodesic angle between the estimated and ground-truth
rotation, computed by [`calcRMD.m`](forDrawingFigures/calcRMD.m), which the tracking script
calls directly — no extra evaluation step is needed.

## 4. GIST-SFW dataset

The **first** sequential RGB-D dataset captured in a San Francisco world — quarter-turn and
half-turn staircases on the GIST campus, recorded with an iPhone 15 Pro Max (RGB + depth +
confidence), including Apple ARKit odometry as a reference.

| Sequence | Total traveling rotation | Download |
|---|:--:|:--:|
| Half-Turn (1) | 360° | [Drive](https://drive.google.com/file/d/1a0MrvL0GwLVSftaS2v9_ocjYTKf-DFSg/view?usp=sharing) |
| Half-Turn (2) | 360° | [Drive](https://drive.google.com/file/d/1JVf-ALRn5_CHngKRNmc7931_l57K1mur/view?usp=sharing) |
| Quarter-Turn (1) | 180° | [Drive](https://drive.google.com/file/d/1b7GDMLK9IKkb-8V0MTJmh5wYjgLdAcw2/view?usp=sharing) |
| Quarter-Turn (2) | 360° | [Drive](https://drive.google.com/file/d/1No39j8VHrOxNVeevmKWyt8SBCz0kWJhy/view?usp=sharing) |
| In-Place Rotation | 1800° | [Drive](https://drive.google.com/file/d/1B4ycDQaqHyo9swFElklbNBIcHVURM_zv/view?usp=sharing) |

We additionally evaluate on the TAMU RGB-D dataset and on ICL-NUIM / TUM RGB-D for the
Manhattan-world baselines.

## 5. Citation

If you use this code or the GIST-SFW dataset, please cite:

```bibtex
@article{ham2025san,
  author  = {Ham, Jungil and Kim, Minji and Kang, Suyoung and Joo, Kyungdon and Li, Haoang and Kim, Pyojin},
  title   = {San Francisco World: Leveraging Structural Regularities of Slope for 3-{DoF} Visual Compass},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {10},
  number  = {1},
  pages   = {382--389},
  year    = {2025},
  doi     = {10.1109/LRA.2024.3504315}
}
```

## 6. Related work

* **SPLiCE: Single-Point LiDAR and Camera Calibration & Estimation Leveraging Manhattan World**, IROS 2025 — [DOI](https://doi.org/10.1109/IROS60139.2025.11247164)
* **Quasi-globally optimal and real-time visual compass in Manhattan structured environments**, RA-L 2022

## 7. License

Released under the [MIT License](LICENSE).

## 8. Acknowledgment

This work was supported by the National Research Foundation of Korea (NRF) grant funded by
the Korea government (MSIT). We thank the authors of
[LSD](http://www.ipol.im/pub/art/2012/gjmr-lsd/) and of the TAMU RGB-D, ICL-NUIM and
TUM RGB-D datasets, and the [Nerfies](https://nerfies.github.io/) template used for the
project page.
