# UR5e Yahtzee Robot

A Universal Robots UR5e rolls five dice from a cup, reads their faces with an Intel RealSense D415 depth camera and collects them with a suction tool. I developed the robotics application for a university project and connected it to a German-language terminal game. Each player gets one roll per turn and chooses where to score it.

![RViz showing the UR5e picking up and transferring a die](docs/media/rviz-dice-pickup.gif)

*Dice pickup and transfer in RViz during the university project.*

## From a roll to a pickup

After the arm tips the cup and moves clear, YOLO locates each die in the colour image and reads its upper face. Aligned depth samples give the distance to the centre of that face. The detector uses the camera calibration to express the pickup point in robot-base coordinates.

For hand–eye calibration, the camera stays fixed while the arm carries a chessboard through several poses. The calibration node pairs OpenCV's board pose for each image with the arm pose at the same timestamp. The QR24 method by Floris Ernst and colleagues uses these pairs to estimate the camera pose relative to the robot base and the board pose relative to the tool mount.

MoveIt 2 plans the pickup with the offset of the suction tip taken into account. After each pickup the game client requests a fresh frame to check that the selected die has disappeared and the others still match. Once all five are off the board, the player confirms the cup's contents and scores the roll.

## ROS 2 packages

| Package | Responsibility |
| --- | --- |
| `camera_control` | D415 image capture, hand–eye calibration and RGB-D dice detection in Python. |
| `arm_control_interface` | The arm action, die message and detection service shared by the client and servers. |
| `arm_control_server` | C++ routines for rolling and picking. Checks the planned trajectory against the MoveIt planning scene before execution. |
| `cpp_kniffel` | C++ terminal game, turn coordination and scoring. |

## Project status

The QR24 solver recovered both known transforms from ten synthetic, noise-free poses and rejected a set of identical poses. Running the workcell requires trained YOLO weights and calibration for the installed camera.

