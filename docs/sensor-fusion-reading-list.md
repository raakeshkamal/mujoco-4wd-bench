# Sensor Fusion / State Estimation Reading List (Full)

Free, text-based material for building estimators on the MuJoCo 4WD buggy.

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
   Full textbook. Covers probability, Kalman filters, nonlinear estimation, pose, and SLAM. Use it as a reference.

4. **Stanford EE363, The Kalman Filter lecture notes** — [PDF](https://ee363.stanford.edu/archive/lectures/kf.pdf)
   Rigorous math if you want the derivation behind the tutorial.

## Stage 1 — IMU and attitude: what your 25 Hz 6-axis module gives you

5. **Kok, Hol, Schön, Using Inertial Sensors for Position and Orientation Estimation** — [arXiv](https://arxiv.org/abs/1704.06053)
   Theory of gyro and accelerometer models and attitude estimation.

6. **Efficient Attitude Estimators: A Tutorial and Survey** — [arXiv](https://arxiv.org/abs/2012.04075)
   Survey of complementary-filter and Kalman-filter attitude methods.

7. **Madgwick, An efficient orientation filter for inertial and inertial/magnetic sensor arrays** — [PDF](https://x-io.co.uk/downloads/madgwick_internal_report.pdf)
   Explains the filter family your module already runs. Useful for understanding yaw drift.

8. **Valenti et al., Keeping a Good Attitude: A Quaternion-Based Orientation Filter for IMUs and MARGs** — [MDPI](https://www.mdpi.com/1424-8220/15/8/19302)
   Open access. Shows the no-magnetometer case and links to open code.

9. **Nitin Sanket, Mathematical Model of an IMU Kalman Filter** — [HTML](https://nitinjsanket.github.io/tutorials/attitudeest/kf)
   Applied walkthrough of an attitude Kalman filter.

## Stage 2 — Wheel odometry, skid-steer kinematics, and calibration

10. **Borenstein & Feng, Measurement and Correction of Systematic Odometry Errors in Mobile Robots** — [PDF](https://johnloomis.org/ece445/topics/odometry/borenstein/paper58.pdf)
    The UMBmark method. Shows how wheel radius and track errors create drift.

11. **Borenstein & Feng, UMBmark: A Benchmark Test for Measuring Odometry Errors** — [PDF](https://johnloomis.org/ece445/topics/odometry/borenstein/paper60.pdf)
    The benchmark procedure you can copy for your buggy.

12. **Borenstein, Gyrodometry: Combining Gyros and Odometry in Mobile Robots** — [PDF](http://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/borenstien_gyro.pdf)
    The closest classic match to your wheel odometry plus gyro setup.

13. **Borenstein, Everett, Feng, Mobile Robot Positioning: Sensors and Techniques** — [PDF](http://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/borenstein_sensor_positioning.pdf)
    Broad background survey of positioning methods.

14. **ETH Zurich ASL, Wheeled Locomotion lecture notes** — [PDF](https://ethz.ch/content/dam/ethz/special-interest/mavt/robotics-n-intelligent-systems/asl-dam/documents/lectures/autonomous_mobile_robots/spring-2015/AMR_week3_wheeled_locomotion.pdf)
    Differential-drive and skid-steer kinematics from first principles.

15. **Caltech, Differential Drive Odometry notes** — [PDF](http://robotics.caltech.edu/wiki/images/d/d5/DiffDriveOdometry.pdf)
    Short derivation of the wheel odometry update equations.

16. **Mandow et al., Experimental Kinematics for Wheeled Skid-Steer Mobile Robots** — [PDF](http://babel.isa.uma.es/_utils/downloads/logdownloads.php?f=downloads%2Fjafma%2Fpapers%2Fmandow2007ekw.pdf&t=pdf&u=jafma)
    Skid-steer model with experimental parameter calibration.

17. **ROS Mobile Robots, Odometry theory** — [HTML](https://ros-mobile-robots.com/theory/modeling-control/odometry)
    Practical differential-drive odometry with code.

## Stage 3 — 2D lidar, scan matching, and SLAM

18. **Grisetti, Stachniss, Burgard, Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters** — [PDF](http://ais.informatik.uni-freiburg.de/staff/stachnis/pdf/grisetti07tro.pdf)
    The Gmapping paper. Particle filter SLAM with 2D lidar.

19. **Grisetti et al., A Tutorial on Graph-Based SLAM** — [PDF](http://ais.informatik.uni-freiburg.de/publications/papers/grisetti10titsmag.pdf)
    Clear introduction to pose graphs and graph optimization.

20. **Olson, Real-Time Correlative Scan Matching** — [PDF](https://april.eecs.umich.edu/pdfs/olson2009icra.pdf)
    The 2D scan matcher used inside Cartographer.

21. **Hess & Kohler, Real-Time Loop Closure in 2D LIDAR SLAM** — [PDF](https://research.google.com/pubs/archive/45466.pdf)
    Cartographer. Submaps, scan matching, and loop closure.

22. **Kohlbrecher et al., A Flexible and Scalable SLAM System with Full 3D Motion Estimation** — [PDF](http://mlab-upenn.github.io/f110/readings/downloads/HectorSLAM11.pdf)
    Hector SLAM. Scan matching with no wheel odometry. Good baseline.

23. **Riisgaard & Blas, SLAM for Dummies** — [PDF](https://raw.githubusercontent.com/hitrobotgroup/mrpt_org/master/man/slam_for_dummies.pdf)
    Beginner tutorial for EKF SLAM with a 2D lidar.

24. **Google Cartographer docs, Algorithm walkthrough** — [HTML](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html)
    Practical explanation of the Cartographer pipeline.

25. **Cadena et al., Past, Present, and Future of SLAM** — [arXiv](https://arxiv.org/abs/1606.05830)
    Survey and perspective on modern SLAM.

## Stage 4 — Fusion in practice, factor graphs, and modern papers

26. **robot_localization docs and paper** — [docs](https://docs.ros.org/en/rolling/p/robot_localization/) and [PDF](https://docs.ros.org/en/kinetic/api/robot_localization/html/_downloads/robot_localization_ias13_revised.pdf)
    The closest blueprint for your first EKF. Fuses wheel odometry, IMU, and pose.

27. **Zhang et al., 2DLIW-SLAM: 2D LiDAR-Inertial-Wheel Odometry with Real-Time Loop Closure** — [arXiv](https://arxiv.org/abs/2404.07644)
    Uses your exact three sensors and a 2D lidar.

28. **Okawara et al., Tightly-Coupled LiDAR-IMU-Wheel Odometry with Online Calibration of a Kinematic Model for Skid-Steering Robots** — [arXiv](https://arxiv.org/abs/2404.02515)
    Skid-steer kinematic calibration inside a tight fusion.

29. **Guadagnino et al., Kinematic-ICP** — [arXiv](https://arxiv.org/abs/2410.10277)
    Adds planar wheel constraints to lidar odometry.

30. **LIWO: Lidar-Inertial-Wheel Odometry** — [arXiv](https://arxiv.org/abs/2302.14298)
    Architecture reference for three-sensor odometry.

31. **Brossard et al., Learning Wheel Odometry and IMU Errors for Localization** — [HAL](https://hal.science/hal-01874593)
    Error modelling for wheel and IMU fusion. Code at [GitHub](https://github.com/CAOR-MINES-ParisTech/lwoi).

32. **Solà et al., A micro Lie theory for state estimation in robotics** — [arXiv](https://arxiv.org/abs/1812.01537)
    Manifold math for when you move past Euler angles.

33. **GTSAM tutorial: Factor Graphs and GTSAM** — [HTML](https://gtsam.org/tutorials/intro.html)
    Practical introduction to factor graphs and graph optimization.

34. **Förster et al., IMU Preintegration on Manifold** — [PDF](http://www.roboticsproceedings.org/rss11/p06.pdf)
    Optional and advanced. Note: at 25 Hz, each IMU factor spans 40 ms.

35. **MuJoCo documentation, XML reference and sensors** — [HTML](https://mujoco.readthedocs.io/en/stable/XMLreference.html)
    Application side for your sim: accelerometer, gyro, framequat, and ray casting.

## Notes on fit

- Items 28, 29, 30, and 34 assume high-rate raw IMU. Read them for structure, not rate.
- Your first estimator should use the IMU quaternion or Euler as a 25 Hz measurement. Do not integrate the raw gyro as a primary source.
- Your lidar at 6 Hz is the main correction for heading drift. Wheel odometry runs at 100 Hz and drives the prediction.
- Proposed DeepTutor knowledge base name: `robot-state-estimation`.
