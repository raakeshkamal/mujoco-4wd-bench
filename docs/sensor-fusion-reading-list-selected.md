# Sensor Fusion / State Estimation — Selected Reading Path

Essential pages, sections, and chapters only. Based on the trimmed reading list.

- **Page numbers are PDF viewer pages** (1-based), not printed page numbers.
- **For Kok:** printed page = PDF page minus 1. Both numbers are given below.
- **Files** live in `~/Documents/robot-state-estimation-material/`. The material folder was not modified.
- **Load:** core reading is about **121,600 words** (from about 495,000), and **139 PDF pages** (from 875).

---

## Repetition found, and what I kept

| Overlap | Decision |
|---|---|
| Welch §1–2 repeats Labbe chapters 01–04 and 06–07 basics | Keep Welch as the short overview. Skip Labbe 01–04. Keep Labbe 05, 06, 09, 11. |
| Kok §4.4 complementary filter repeats Madgwick §3 | Skip Kok §4.4. Keep Madgwick filter derivation. |
| Kok §4.1–4.2 optimization smoothing repeats graph SLAM material | Skip for now. Covered by Grisetti and GTSAM sections. |
| ETH notes repeat differential-drive kinematics | Keep ETH slides 7–16 and 21–25. ETH has no skid-steer; Mandow covers skid-steer. |
| Olson scan matching is the method inside Cartographer | Keep Olson full method. Read Cartographer only system and loop-closure sections. |
| Grisetti graph SLAM tutorial repeats GTSAM theory | Keep Grisetti for theory. Read GTSAM only Overview and sections 1–4 for code. |
| robot_localization docs repeat the paper | Keep the paper and 4 relevant docs sections. Skip GPS / NavSat sections. |
| 2DLIW-SLAM and Okawara both do lidar + IMU + wheel | Keep both methods. Skip both experiment sections. |
| Barfoot covers most of the list | Reference only. No assigned pages. Lookup four chapters. |
| Cadena survey repeats general SLAM history | Optional. Intro and conclusion only. |

---

## Phase 1 — Foundations and IMU

### 1. Welch & Bishop, An Introduction to the Kalman Filter
File: `01-foundations/01-welch-bishop-introduction-kalman-filter.pdf`

- Read: **p1–10** — §1 The Discrete Kalman Filter; §2 The Extended Kalman Filter.
- Skip: p11–15 (§3 worked example); p16 (references).
- 10 pages, 3,844 words.

### 2. Labbe, Kalman and Bayesian Filters in Python
Folder: `01-foundations/02-labbe-kalman-bayesian-filters-python/`

Read these notebooks (in order):

| Notebook | Words |
|---|---:|
| `05-Multivariate-Gaussians.ipynb` | 6,562 |
| `06-Multivariate-Kalman-Filters.ipynb` | 15,090 |
| `09-Nonlinear-Filtering.ipynb` | 3,694 |
| `11-Extended-Kalman-Filters.ipynb` | 4,894 |
| **Phase 1 total** | **30,240** |

- Read in Phase 2: `12-Particle-Filters.ipynb` (7,094 words).
- Optional: `07-Kalman-Filter-Math.ipynb` (9,293), `08-Designing-Kalman-Filters.ipynb` (16,293), `10-Unscented-Kalman-Filter.ipynb` (11,770).
- Skip: 00–04, 13, 14, all appendices.

### 3. Kok, Hol, Schön, Using Inertial Sensors for Position and Orientation Estimation
File: `02-imu-attitude/04-kok-hol-schon-using-inertial-sensors.pdf`

| Read | Printed pages | PDF pages |
|---|---|---|
| Ch 2 Inertial Sensors | 9–13 | 10–14 |
| Ch 3 §3.2–3.5 (orientation parametrization, probabilistic models, measurement models, state choice) | 17–26 | 18–27 |
| Ch 3 §3.7 Resulting probabilistic models | 29–30 | 30–31 |
| Ch 4 §4.3 Extended Kalman filtering | 37–41 | 38–42 |
| Ch 4 §4.6 Extending to pose estimation | 56–58 | 57–59 |

- Skip: Ch 1, §3.1, §3.6, §4.1–4.2, §4.4 (covered by Madgwick), §4.5, Ch 5–8, appendices.
- 25 pages, 12,363 words.

### 4. Madgwick, An efficient orientation filter
File: `02-imu-attitude/05-madgwick-orientation-filter.pdf`

- Read: **p3–13** — §1 Introduction; §2 Quaternion representation; §3 Filter derivation (including 3.5 gyro bias drift and 3.6 filter gains).
- Read: **p23–25** — §5.4 sampling rate vs performance; §5.5 gyro bias drift; §6 discussion; §7 conclusions.
- Skip: p1–2, p14–22 (experiments and results), p26–32 (references and appendices).
- 14 pages, 5,767 words.

### 5. Barfoot, State Estimation for Robotics — lookup only
File: `01-foundations/03-barfoot-state-estimation-for-robotics-2024.pdf`

Do not read cover to cover. Look up only:

| Chapter | PDF pages |
|---|---|
| Ch 3 Linear-Gaussian Estimation | 63–124 |
| Ch 4 Nonlinear Non-Gaussian Estimation | 125–190 |
| Ch 8 Matrix Lie Groups | 299–394 |
| Ch 9 Pose Estimation Problems | 397–454 |

Skip everything else.

---

## Phase 2 — Wheel odometry, wheeled kinematics, and 2D lidar

### 6. Borenstein & Feng, Measurement and Correction of Systematic Odometry Errors
File: `03-wheel-odometry/06-borenstein-feng-systematic-odometry-errors.pdf`

- Read: **p1–13** — abstract, §1 introduction, §2 properties of odometry errors, §3 measurement including the UMBmark procedure.
- Read: **p19** — §4.2 Compensation for systematic odometry errors.
- Read: **p23** — §6 Conclusions.
- Skip: p14–18 (detailed error math), p20–22 (experiments), p24–26 (references).
- 15 pages, 5,785 words.

### 7. Borenstein, Gyrodometry
File: `03-wheel-odometry/07-borenstein-gyrodometry.pdf`

- Read: **all p1–6**.
- 6 pages, 3,764 words.

### 8. ETH Zurich ASL, Wheeled Locomotion notes
File: `03-wheel-odometry/08-eth-wheeled-locomotion-notes.pdf`

- Read: **p7–16** — wheeled kinematics, general wheel equation, differential kinematics, differential drive worked example and summary.
- Read: **p21–25** — computing wheel odometry.
- Skip: p1–6 (admin and motivation), p17–20 (omnidirectional robot, steering angle).
- 15 slides, 1,104 words. These notes cover differential drive only. Mandow covers skid-steer.

### 9. Mandow et al., Experimental Kinematics for Wheeled Skid-Steer Mobile Robots
File: `03-wheel-odometry/09-mandow-experimental-kinematics-skid-steer.pdf`

- Read: **all p1–6**.
- 6 pages, 4,541 words.

### 10. Labbe, Particle Filters (before Gmapping)
File: `01-foundations/02-labbe-kalman-bayesian-filters-python/12-Particle-Filters.ipynb`

- Read: the whole notebook.
- 7,094 words.

### 11. Grisetti, Stachniss, Burgard, Rao-Blackwellized Particle Filters (Gmapping)
File: `04-lidar-slam/10-grisetti-improved-techniques-grid-mapping-rbpf.pdf`

- Read: **p1–6** — abstract, §I introduction, §II RBPF mapping, §III improved proposals and adaptive resampling, algorithm, implementation.
- Read: **p11** — §VIII Conclusions.
- Skip: p7–10 (experiments and related work), p12 (references).
- 7 pages, 6,377 words.

### 12. Grisetti et al., A Tutorial on Graph-Based SLAM
File: `04-lidar-slam/11-grisetti-tutorial-graph-based-slam.pdf`

- Read: **p1–9** — everything except references.
- Skip: p10–11 (references).
- 9 pages, 6,910 words.

### 13. Olson, Real-Time Correlative Scan Matching
File: `04-lidar-slam/12-olson-real-time-correlative-scan-matching.pdf`

- Read: **p1–4** — intro, prior work, approach, lookup-table rasterization, multi-level resolution, covariance.
- Read: **p7** — §V Conclusions.
- Skip: p5–6 (results and comparisons).
- 5 pages, 4,248 words.

### 14. Hess & Kohler, Real-Time Loop Closure in 2D LIDAR SLAM
File: `04-lidar-slam/13-hess-kohler-real-time-loop-closure-2d-lidar-slam.pdf`

- Read: **p1–4** — intro, related work, local 2D SLAM, closing loops, branch-and-bound scan matching algorithms.
- Read: **p7** — §VII Conclusions.
- Skip: p5–6 (experiments), p8 (references).
- 5 pages, 3,960 words.

---

## Phase 3 — Fusion in practice and modern papers

### 15. robot_localization paper
File: `05-fusion-modern/14a-robot-localization-paper.pdf`

- Read: **all p1–6**.
- 6 pages, 3,962 words.

### 16. robot_localization documentation
File: `05-fusion-modern/14b-robot-localization-docs.md`

| Read section | Words |
|---|---:|
| `index` | 350 |
| `configuring_robot_localization` | 1,293 |
| `preparing_sensor_data` | 1,504 |
| `state_estimation_nodes` | 3,380 |
| **Total** | **6,527** |

- Skip: `navsat_transform_node`, `integrating_gps`, `migrating_from_robot_pose_ekf`, `lifecycle_support`.

### 17. Zhang et al., 2DLIW-SLAM
File: `05-fusion-modern/15-zhang-2dliw-slam.pdf`

- Read: **p1–2** — abstract and introduction.
- Read: **p4–8** — system overview, front-end odometry (points and lines, line constraints, IMU preintegration, wheel odometry, ground constraint, joint optimization, initialization), global optimization and mapping.
- Read: **p11** — conclusion.
- Skip: p3 (related work), p9–10 (experiments), p12–13 (references).
- 8 pages, 5,013 words.

### 18. Okawara et al., Tightly-Coupled LiDAR-IMU-Wheel Odometry for Skid-Steering Robots
File: `05-fusion-modern/16-okawara-tightly-coupled-lidar-imu-wheel-skid-steering.pdf`

- Read: **p1–2** — introduction.
- Read: **p3–7** — methodology: system overview, matching cost factor, IMU preintegration factor, wheel odometry factor, kinematic parameter factors, uncertainty estimation.
- Read: **p10** — conclusion.
- Skip: p8–9 (experiments), p11–12 (references).
- 8 pages, 5,813 words.

### 19. GTSAM tutorial: Factor Graphs and GTSAM
File: `05-fusion-modern/17-gtsam-factor-graphs-tutorial.md`

- Read: **Overview, §1 Factor Graphs, §2 Modeling Robot Motion, §3 Robot Localization, §4 PoseSLAM** (lines 1–709 of the file).
- Skip: §5 Landmark-based SLAM, §6 Structure from Motion, §7 Mapping, §8 More Applications, references.
- 4,286 words.

---

## Optional

### 20. Cadena et al., Past, Present, and Future of SLAM
File: `06-optional-background/18-cadena-past-present-future-slam.pdf`

- Read: **p1–3** (abstract and §I Introduction) and **p18–19** (§X Conclusion).
- Skip: everything else.
- 5 pages, 4,080 words.

### Optional Labbe chapters

- `07-Kalman-Filter-Math.ipynb` (9,293 words)
- `08-Designing-Kalman-Filters.ipynb` (16,293 words)
- `10-Unscented-Kalman-Filter.ipynb` (11,770 words)

---

## Load summary

| Part | Words | Pages |
|---|---:|---:|
| Phase 1 | 52,214 | 49 PDF pages + 4 Labbe chapters |
| Phase 2 | 43,783 | 68 PDF pages + 1 Labbe chapter (12) |
| Phase 3 | 25,601 | 22 PDF pages + docs + GTSAM |
| **Core total** | **121,598** | **139 PDF pages** |
| Optional | 4,080 + 37,356 | 5 PDF pages + 3 Labbe chapters |

At 200 words a minute, the core is about 10 hours. Phase 1 plus the robot_localization paper and docs is about 62,700 words (roughly 5 hours), and that is enough to build the first wheel + IMU EKF.
