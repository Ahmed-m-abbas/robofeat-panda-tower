# Panda robot arm builds a tower

The complete code from the RoboFeat video **"Program a Robot Arm to Build a Tower | Webots Python Tutorial"**.
One Python file builds a floor and twelve cubes in the free simulator Webots, and moves the Franka Panda arm: arm maths, soft moves inside the real speed limits, and weak eyes that get better when they look again.

## What you need
- Python 3 (tested with 3.13.3). On Windows, tick "Add python.exe to PATH".
- [Webots R2027a](https://cyberbotics.com). Tested on Windows.

## Run it
1. In Webots, make a new project with a new world. No background picture and no light are needed.
2. In the scene tree, set `WorldInfo` > `basicTimeStep` to `8`.
3. Click `Background`, press +, type `Panda`, and add `Panda (Robot)`. The first time, this needs internet.
4. Set its `supervisor` to `TRUE`.
5. Put `tower_builder.py` in `controllers/tower_builder/` inside your project.
6. Set the Panda's `controller` to `tower_builder`.
7. Save the world, press Reset, then Run.

You should see `7 cubes in 51 seconds - the tower fell`.

## Try this
Change the numbers at the top of the file. Full towers of 12 cubes in 20 starts:
| Setting | Full towers |
|---|---|
| `LOOKS = 1` | 0 of 20 |
| `LOOKS = 2` | 7 of 20 |
| `LOOKS = 3` | 9 of 20 |
| `LOOKS = 5` | 13 of 20 |
| `LOOKS = 10` | 18 of 20 |
| `LOOKS = 30` | 20 of 20 |
| `LOOKS = 10`, `SPEED = 2.0` | 0 of 20 |

Keep `MARK` near the robot. If it is too far away, Python says `math domain error`.

## Credits
Simulator: Webots by Cyberbotics (Apache 2.0). Robot model: Franka Emika Panda, Webots version (Apache 2.0), not included here.
Not made, sponsored or endorsed by Franka or Cyberbotics.
