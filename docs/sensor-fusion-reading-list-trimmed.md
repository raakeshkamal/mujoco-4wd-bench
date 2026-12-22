# Sensor Fusion / State Estimation Reading List (Trimmed)

Free, text-based material for building estimators on the MuJoCo 4WD buggy.
Trimmed to remove overlapping material. MuJoCo docs removed (vibe-coded).

## Rig constraints

- **Wheel odometry:** 4WD skid-steer, 440 ticks per wheel rev, odometry at 100 Hz.
- **IMU:** Yahboom 6-axis module. Filtered output at 25 Hz per frame type (raw, quaternion, Euler). No magnetometer. Gyro is zeroed when still. Yaw drifts about -0.635 deg/min.
- **2D lidar:** YDLIDAR T-mini Plus, 6 Hz, about 654 points per lap, 4000 points/s, 0.05 to 12 m.

## Stage 0 — Foundations: probability, least squares, Kalman filtering

1. **Welch & Bishop, An Introduction to the Kalman Filter** — [PDF](https://techreports.cs.unc.edu/papers/95-041.pdf)
   The classic short tutorial. Start here for the prediction and update steps.

2. **Roger Labbe, Kalman and Bayesian Filters in Python** — [GitHub book](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)
   Free online book with Python notebooks. Covers Kalman, extended Kalman, unscented Kalman, particle filters, and smoothing. Best hands-on companion.

3. **Tim Barfoot, State Estimation for Robotics** — [free PDF](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser24.pdf)
   Full textbook reference. Covers probability, Kalman filters, nonlinear estimation, pose, and SLAM. Use for reference, not a cover-to-cover read.

## Stage 1 — IMU and attitude

4. **Kok, Hol, Schön, Using Inertial Sensors for Position and Orientation Estimation** — [arXiv](https://arxiv.org/abs/1704.06053)
   Theory of gyro and accelerometer models and attitude estimation.

5. **Madgwick, An efficient orientation filter for inertial and inertial/magnetic sensor arrays** — [PDF](https://x-io.co.uk/downloads/madgwick_internal_report.pdf)
   Explains the filter family your module already runs. Useful for understanding yaw drift.

## Stage 2 — Wheel odometry, skid-steer kinematics, and calibration

6. **Borenstein & Feng, Measurement and Correction of Systematic Odometry Errors in Mobile Robots** — [PDF](https://johnloomis.org/ece445/topics/odometry/borenstein/paper58.pdf)
   The UMBmark method. Shows how wheel radius and track errors create drift.

7. **Borenstein, Gyrodometry: Combining Gyros and Odometry in Mobile Robots** — [PDF](http://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/borenstien_gyro.pdf)
   The closest classic match to your wheel odometry plus gyro setup.

8. **ETH Zurich ASL, Wheeled Locomotion lecture notes** — [PDF](https://ethz.ch/content/dam/ethz/special-interest/mavt/robotics-n-intelligent-systems/asl-dam/documents/lectures/autonomous_mobile_robots/spring-2015/AMR_week3_wheeled_locomotion.pdf)
   Differential-drive and skid-steer kinematics from first principles.

9. **Mandow et al., Experimental Kinematics for Wheeled Skid-Steer Mobile Robots** — [PDF](http://babel.isa.uma.es/_utils/downloads/logdownloads.php?f=downloads%2Fjafma%2Fpapers%2Fmandow2007ekw.pdf&t=pdf&u=jafma)
   Skid-steer model with experimental parameter calibration.

## Stage 3 — 2D lidar, scan matching, and SLAM

10. **Grisetti, Stachniss, Burgard, Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters** — [PDF](http://ais.informatik.uni-freiburg.de/staff/stachnis/pdf/grisetti07tro.pdf)
    The Gmapping paper. Particle filter SLAM with 2D lidar.

11. **Grisetti et al., A Tutorial on Graph-Based SLAM** — [PDF](http://ais.informatik.uni-freiburg.de/publications/papers/grisetti10titsmag.pdf)
    Clear introduction to pose graphs and graph optimization.

12. **Olson, Real-Time Correlative Scan Matching** — [PDF](https://april.eecs.umich.edu/pdfs/olson2009icra.pdf)
    The 2D scan matcher used inside Cartographer.

13. **Hess & Kohler, Real-Time Loop Closure in 2D LIDAR SLAM** — [PDF](https://research.google.com/pubs/archive/45466.pdf)
    Cartographer. Submaps, scan matching, and loop closure.

## Stage 4 — Fusion in practice, factor graphs, and modern papers

14. **robot_localization docs and paper** — [docs](https://docs.ros.org/en/rolling/p/robot_localization/) and [PDF](https://docs.ros.org/en/kinetic/api/robot_localization/html/_downloads/robot_localization_ias13_revised.pdf)
    The closest blueprint for your first EKF. Fuses wheel odometry, IMU, and pose.

15. **Zhang et al., 2DLIW-SLAM: 2D LiDAR-Inertial-Wheel Odometry with Real-Time Loop Closure** — [arXiv](https://arxiv.org/abs/2404.07644)
    Uses your exact three sensors and a 2D lidar.

16. **Okawara et al., Tightly-Coupled LiDAR-IMU-Wheel Odometry with Online Calibration of a Kinematic Model for Skid-Steering Robots** — [arXiv](https://arxiv.org/abs/2404.02515)
    Skid-steer kinematic calibration inside a tight fusion.

17. **GTSAM tutorial: Factor Graphs and GTSAM** — [HTML](https://gtsam.org/tutorials/intro.html)
    Practical introduction to factor graphs and graph optimization.

## Optional background

18. **Cadena et al., Past, Present, and Future of SLAM** — [arXiv](https://arxiv.org/abs/1606.05830)
    Survey and perspective on modern SLAM.

## Notes on fit

- Items 15 and 16 assume a higher-rate raw IMU than yours. Read them for structure, not rate.
- Your first estimator should use the IMU quaternion or Euler as a 25 Hz measurement. Do not integrate the raw gyro as a primary source.
- Your lidar at 6 Hz is the main correction for heading drift. Wheel odometry runs at 100 Hz and drives the prediction.
- Proposed DeepTutor knowledge base name: `robot-state-estimation`.
