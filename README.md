# ur3_chess_player

A control system for the **UR3** collaborative robot that plays a physical game of chess against a human.
The robot follows the game with a camera, recognizes the human's moves, picks a reply with the **Stockfish** engine
and moves the pieces on the board by itself.

[![Demo](resources/demo.gif)](resources/demo.mp4)

*Click the animation to watch the full demo video (2 min).*

> Engineering thesis: *UR3 robot control system for human-robot interaction through a chess game*
> (*System sterowania robotem UR3 w celu interakcji z człowiekiem na przykładzie rozgrywki szachowej*),
> Igor Siata, AGH University of Krakow, Faculty of EAIiIB, Automatic Control and Robotics,
> [Full thesis (PDF, in Polish)](projekt_dyplomowy.pdf)

## Key features

- **Autonomy**: closed game loop, from human move detection to the chess engine to the robot's move.
- **Safety**: cobot with a 50 N force limit (stops on contact with a human), reduced speed, and the arm retreats from the board after every move.
- **Accuracy and repeatability**: collision-free trajectories from MoveIt2 / MoveIt Task Constructor, vertical approach to pieces.
- All move types are supported: regular move, capture, castling, promotion, capture with promotion.
- Graphical interface with game state, move history and error reporting.

## Architecture

![System architecture](resources/diagram_eng.svg)

Green: ROS2 nodes written for this project. White: off-the-shelf components. Blue: physical devices.

| Component | Description | Code |
|---|---|---|
| Move execution | C++ node (`MakeMove` service), plans and executes the motion sequence with MoveIt Task Constructor (OMPL RRTConnect planner, KDL solver) | `ros2_ws/src/ur3_tcp/src/arm_mover_task.cpp` |
| Gripper driver | `gripper_cmd` service; sends servo positions to the ESP32 over TCP/Wi-Fi, jaw opening depends on the piece | `ros2_ws/src/computer_opponent/computer_opponent/gripper_driver.py` |
| Gripper firmware | ESP32 application (Waveshare Servo Driver) driving two ST3215 servos in sync, TCP server | `servo_control/` |
| Chess engine | Stockfish through `python-chess`, adjustable skill level, sends the chosen move for execution | `ros2_ws/src/computer_opponent/computer_opponent/stockfish_node.py` |
| Human move detection | Board calibration + per-square CNN classification, move legality check | `ros2_ws/src/computer_opponent/computer_opponent/human_move_detection.py`, `chess_cnn.py` |
| GUI | tkinter app: whose turn it is, detection and robot status, move history, board calibration and game start buttons | `ros2_ws/src/computer_opponent/computer_opponent/ui_tkinter.py` |
| Robot model | UR3 URDF extended with a gripper cylinder (+20 mm) and a chessboard model for collision checking | `ros2_ws/src/ur3_tcp/urdf/` |
| MoveIt config | MoveIt2 configuration for the UR3 with the gripper | `ros2_ws/src/ur_tcp_moveit_config/` |

Connections: PC ↔ UR3 over Ethernet (`ur_robot_driver`), PC ↔ gripper over Wi-Fi (TCP), USB camera mounted above the board.

### Moving pieces

The robot approaches and leaves a piece vertically (along Z) so it does not hit neighbouring pieces, and releases
pieces 4 mm above the square.

| Move type | Execution |
|---|---|
| Regular | above source square → down → close → up → above target square → down → open → up → home pose |
| Capture | captured piece goes to a box next to the board, then a regular move of the capturing piece |
| Castling | regular move of the king, then of the rook |
| Promotion | pawn goes to the box, a spare queen is taken from a fixed spot next to the board and placed on the promotion square |
| Capture with promotion | capture, then promotion |

Jaw opening (found experimentally): pawn/knight 6.5 mm, bishop/rook 11.5 mm, queen/king 16 mm.

### Human move detection

1. **Calibration** (once, on an empty board): `cv2.findChessboardCorners`, then extrapolation to the 4 outer corners, then a homography with `cv2.getPerspectiveTransform`.
2. **Every second**: the frame is warped to a top-down view (`cv2.warpPerspective`); frames with motion (e.g. the player's hand) are skipped.
3. Once the scene is stable, each of the 64 squares is classified by a CNN as *white piece / black piece / empty*.
4. Comparing with the stored game state gives the move (1 disappeared + 1 appeared = move/capture, 2 + 2 = castling, anything else = illegal).
5. Legality is checked with `python-chess`; an illegal move shows a message and the system keeps waiting.

CNN (PyTorch): 3 convolutional layers, 12,179 parameters, 64×64 px input; ~130 images per class, brightness augmentation,
50 epochs, Adam, cross-entropy loss. Test accuracy 97–100%, whole-frame processing ≤ 52 ms (RTX 3050 Ti).

![CNN architecture](resources/cnn.png)

## Assumptions and limitations

- The board is in a fixed, known position (center 0.3 m from the robot along Y).
- Pieces stand in the center of their squares.
- Promotion is always to a queen (spare queens are 3D printed and kept in a fixed spot next to the board).
  An analysis of 1,497,237 Lichess games (January 2015, `promotions_count/count_promotions.py`) showed a promotion in 12.44% of games, 96.22% of them to a queen.
- The human plays white.

## Hardware

- Universal Robots UR3 (CB3 series)
- 3D printed lever gripper (design: Daniel Głąbicki, KN Focus) with 2× Waveshare ST3215 servos
- Waveshare Servo Driver with ESP32
- USB camera above the board (1920×1080)
- PC, optionally with an NVIDIA GPU (the CNN also runs on CPU)

## Requirements

- Ubuntu 22.04, ROS2 Humble
- `Universal_Robots_ROS2_Driver` (`ur_robot_driver`), MoveIt2, MoveIt Task Constructor, `v4l2_camera`
- Python: `python-chess`, `torch`, `torchvision`, `opencv-python`, `cv_bridge`, `Pillow`, `numpy`
- Stockfish (`sudo apt install stockfish`, expected at `/usr/games/stockfish`)
- For testing without the robot: URSim in Docker (with the External Control URCap installed)

## Build

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

The gripper firmware (`servo_control/servo_control.ino`) is flashed to the ESP32 from the Arduino IDE. Wi-Fi credentials go in
`servo_control/secrets.h` (not in the repository):

```c
#define SECRET_SSID "network_name"
#define SECRET_PASS "password"
```

## Configuration

Hardcoded values to adjust for your setup:

| What | Where |
|---|---|
| Robot IP (`192.168.0.10`) | `scripts/tmux.bash` |
| Gripper ESP32 IP and port (`192.168.0.120:4210`) | `gripper_driver.py` (`ESP_IP`, `ESP_PORT`) |
| CNN weights path (`model_weights_3.pth`, not in the repository) | `human_move_detection.py` |
| Stockfish path | `stockfish_node.py` (`engine_path`) |
| Camera device (`/dev/video0`) | `ros2_ws/src/computer_opponent/launch/game_pve.launch.py` |

## Running

`scripts/tmux.bash` builds the workspace and opens a tmux session with URSim (Docker), `ur_robot_driver`, the gripper driver
and the move execution node with MoveIt2 (RViz2). To start it by hand, run each step in its own terminal (after `source install/setup.bash`):

```bash
# 1. Robot driver (real UR3 or URSim)
ros2 launch ur_robot_driver ur3.launch.py robot_ip:=192.168.0.10 launch_rviz:=false

# 2. Gripper driver
ros2 run computer_opponent gripper_driver

# 3. MoveIt2 + move execution node (arm_mover_task) + RViz2
ros2 launch ur3_tcp ur_moveit2.launch.py

# 4. Game: camera + human move detection + Stockfish
ros2 launch computer_opponent game_pve.launch.py stockfish_skill_lvl:=1

# 5. GUI
ros2 run computer_opponent ui_tkinter
```

In the GUI, calibrate on the empty board (detect chessboard), set up the pieces and start the game.

Other modes:
- `game_two_robots.launch.py`: Stockfish vs Stockfish (tests move execution without the camera),
- `game_pvp.launch.py`: two humans, the system only tracks the game.

## Repository layout

```
ros2_ws/src/
  computer_opponent/     # Python nodes: Stockfish, move detection, CNN, gripper, GUI, launch files
  ur3_tcp/               # C++ move execution node, URDF with gripper, msg/srv/action, MoveIt launch files
  ur_tcp_moveit_config/  # MoveIt2 configuration
servo_control/           # ESP32 gripper firmware
promotions_count/        # promotion statistics (Lichess)
resources/               # diagrams (system, CNN), demo video
scripts/                 # tmux startup script
```

## Future work

- Locate the board relative to the robot, so it can be placed anywhere in the workspace.
- Detect the board geometry with pieces on it.
- A gripper with better geometry and pressure sensors.
- Recognize piece types, not just colours, to start from any position.
- Take piece positions into account during planning (shorter trajectories).
- Locate a piece precisely within its square.
- Different engine play styles (aggressive, defensive).
