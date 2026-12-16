# Autonomous Pick and Place Robot

**A vision-guided robot arm that finds colored foam balls, picks them up, and sorts them into bins by color.**

An Intel RealSense camera watches the workspace. The software detects red, orange, yellow, and blue balls, works out where each one is relative to the robot, and drives an OpenManipulator-X arm through a smooth trajectory to grasp the ball and drop it in the matching bin. It then looks again and repeats.

<p align="center">
  <img src="docs/images/hero.jpg" alt="OpenManipulator-X arm carrying a yellow ball toward the yellow bin, with red and blue balls still on the workspace" width="720">
</p>

<!-- TODO: replace the line below with: **[Watch the project video](YOUR_VIDEO_URL)** -->
> **Project video:** link coming soon.

Final project for EE 471: Vision-Based Robotic Manipulation, Fall 2024, California Polytechnic State University.

## How it works

```mermaid
flowchart LR
    cam[RealSense color frame] --> det[HSV color masks<br>+ circularity check]
    det --> pnp[Ball position in<br>camera frame, PnP]
    cal[AprilTag calibration] --> tf
    pnp --> tf[Ball position in<br>robot frame]
    tf --> traj[Quintic trajectory<br>in task space]
    traj --> ik[Inverse kinematics]
    ik --> arm[Joint and gripper<br>commands]
    arm -->|next ball| cam
```

**1. Detect.** The arm moves out of the camera's view and opens the gripper. The color frame is converted to HSV and thresholded once per color. Contours count as balls if they are larger than 200 px² and have a circularity (4πA / P²) between 0.5 and 1.2. Each one yields a color, centroid, and radius.

<p align="center">
  <img src="docs/images/ball-detection.jpg" alt="Camera view with red, orange, yellow, and blue balls outlined and labeled" width="480">
  <br><em>Detection during early testing. The color thresholds were later retuned for the final workspace.</em>
</p>

**2. Locate.** The ball's known 15 mm radius and its apparent radius in pixels give four matching points, which OpenCV's `solvePnP` turns into a 3D position in the camera frame. The depth stream is not used. A 4×4 calibration matrix then converts that position to the robot's frame.

**3. Plan.** The trajectory passes through five task-space setpoints, taking 2 s per segment:

| Setpoint | x, y (mm) | z (mm) | Pitch |
| :-- | :-- | :-- | :-- |
| Start | 100, 0 | 100 | -90° |
| Above the ball | ball position | 100 | -90° |
| At the ball (gripper closes) | ball position | 30 | -90° |
| Above the ball | ball position | 100 | -90° |
| Over the bin (gripper opens) | bin position | 150 | 0° |

Quintic polynomials bring velocity and acceleration to zero at every setpoint, with 498 waypoints in between.

**4. Move.** Each waypoint is converted to four joint angles with closed-form inverse kinematics. Solutions outside the joint limits are rejected, and the elbow-up solution is preferred.

<p align="center">
  <img src="docs/images/pick-sequence.jpg" alt="Four video frames: the arm approaches a yellow ball, grasps it, carries it, and drops it in the yellow bin" width="720">
</p>

### Calibration

The camera can stand anywhere with a clear view of the workspace, as long as it is calibrated there. A printed sheet of 12 AprilTags is placed at known positions in front of the robot. The calibration script measures each tag in the camera frame and uses the Kabsch algorithm to find the transform to the robot frame. In our calibration tests, the mean position error was 1.53 mm.

<p align="center">
  <img src="docs/images/apriltag-layout.png" alt="Calibration sheet: three rows of four 40 mm AprilTags spaced 20 mm apart, the first row 44 mm from the robot base center" width="480">
</p>

### Kinematic model

Both forward and inverse kinematics use these link lengths and Denavit–Hartenberg parameters:

<p align="center">
  <img src="docs/images/kinematic-model.png" alt="Hand-drawn diagram of the four-joint arm with coordinate frames, link lengths, and a DH parameter table" width="640">
</p>

## Hardware

- ROBOTIS OpenManipulator-X, with Dynamixel XM430-W350 motors (IDs 11–14 for the joints, 15 for the gripper, 1 Mbps)
- USB serial interface to the motors, and the arm's power supply
- Intel RealSense D435 camera on a tripod
- Foam balls, 30 mm in diameter, in red, orange, yellow, and blue
- Four bins
- Printed calibration sheet: 12 AprilTags (tag36h11, IDs 0–11, 40 mm), laid out as shown above

The bins go at these positions in the robot frame, where x points away from the base:

| Bin | x (mm) | y (mm) |
| :-- | :-- | :-- |
| Red | 0 | -220 |
| Orange | 120 | -220 |
| Yellow | 120 | 220 |
| Blue | 0 | 220 |

<p align="center">
  <img src="docs/images/workspace.jpg" alt="Workspace with the arm at the back, orange and red bins on the left, yellow and blue bins on the right, and three balls on a sheet in the middle" width="640">
</p>

## Software

Python 3 on Windows, with the packages in [`requirements.txt`](requirements.txt). The code was checked with Python 3.11. The arm is found by looking for a `COM` port, so Linux and macOS need a change to `find_device_name()` in [`OM_X_arm.py`](pick_and_place/classes/OM_X_arm.py).

## Running it

1. Install the dependencies:

   ```
   git clone https://github.com/ecpasos/autonomous_pick_and_place_robot.git
   cd autonomous_pick_and_place_robot
   pip install -r requirements.txt
   ```

2. Connect the camera and the powered arm over USB, and keep the area around the arm clear.

3. Place the calibration sheet, with tags ordered by ID from -y to +y, starting with the row nearest the robot. Then calibrate:

   ```
   python labs/lab6_2.py
   ```

   This saves `pick_and_place/camera_robot_transform.npy`. The file is not in the repo because it only applies to one camera position. Repeat this step whenever the camera moves.

4. Check the calibration with `python labs/lab6_3.py`, which prints the live position of any tag in the robot frame. Press `q` in the image window to quit. If the positions are wrong, calibrate again: the script saves a result even when it did not see all 12 tags.

5. Cover the tags with a blank sheet, add the balls and bins, and start sorting:

   ```
   python pick_and_place/sort_balls.py
   ```

   The arm starts moving immediately. Press `q` in the image window to stop after the current cycle.

## Repository layout

```
pick_and_place/               The final project
  sort_balls.py               Main program: detect, plan, pick, and sort
  ball_detection.py           Color and shape detection
  AprilTags.py                AprilTag and ball position estimation
  Realsense.py                Camera interface
  TrajPlanner.py              Cubic and quintic trajectories
  classes/
    Robot.py                  Kinematics, Jacobian, and joint commands
    OM_X_arm.py               Serial connection to the arm
    DX_XM430_W350.py          Motor driver
labs/                         Earlier course labs
docs/images/                  Images used in this README
```

## Results

The robot sorted all four colors into their bins. The table compares the calculated ball positions with hand measurements:

| Ball | Calculated x, y (mm) | Measured x, y (mm) |
| :-- | :-- | :-- |
| Orange | 96, 2 | 115, 0 |
| Blue | 53.36, -62 | 61, -70 |
| Red | 63, 43.31 | 83, 41 |
| Yellow | 160.68, -75.44 | 172, -85 |

The calculated x was consistently short, so the program adds a fixed 10 mm offset in x. The pick height is also fixed, because the calculated z varied across the workspace.

## Known limitations

- The color thresholds depend on the lighting and may need retuning in [`ball_detection.py`](pick_and_place/ball_detection.py).
- The arm follows the planned path without visual feedback, so a ball that moves after detection is missed.
- A ball outside the arm's reach stops the program with an error.
- Only one ball is handled per image. Balls are picked in color order: red, orange, yellow, then blue.

## Labs

The project was built up over the course. [`labs/`](labs) holds the earlier exercises, which share the modules in `pick_and_place/`:

| Labs | Topic |
| :-- | :-- |
| 1 | Joint control and reading the motors |
| 2 | Forward kinematics |
| 3 | Inverse kinematics |
| 4 | Trajectory planning |
| 5 | Velocity kinematics |
| 6 | Camera-to-robot calibration with AprilTags |
| 7 | Visual servoing with PID control |

## Credits

Built by Eugenio Pasos as part of a lab team. The course was taught by Siavash Farzan, who wrote the original robot, motor, camera, and AprilTag interface classes.
