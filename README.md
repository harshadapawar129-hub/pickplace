# ROS 2 Lyrical pick-and-place (UR5e + IODD gripper)

A containerized application in which a simulated camera reports objects, a UR5e
(mock hardware) picks a valid one and places it, and an IODD-described gripper is
controlled over MQTT.

## Build and run (needs Docker with Compose)

    git clone https://github.com/harshadapawar129-hub/pickplace.git
    cd pickplace
    docker compose up --build

The last command builds and runs everything. To do the two separately:

    docker compose build   # build only
    docker compose up      # run

The demo runs one cycle, then stops all processes. Ctrl+C stops it early.

## Technologies
ROS 2 Lyrical (Python), Universal Robots ROS 2 driver, TF2, vision_msgs,
Mosquitto, paho-mqtt, Docker Compose.

## Sequence
HOME > PRE_GRASP > GRASP > CLOSE > VERIFY > LIFT > PLACE > OPEN > RETREAT > HOME

If the grasp is missed or the part drops while carried, the gripper reopens, the
arm goes home and the cycle is retried (3 attempts in total).

## System
| File | Role |
|---|---|
| vision_node.py | publishes `/detections` and the camera TF |
| gripper.py | IODD parser and gripper simulation |
| gripper_node.py | MQTT bridge for the gripper |
| pick_place_node.py | filtering, sequence, grip monitoring, retries |
| kinematics.py | inverse kinematics, tool pointing down |

Detections are rejected if invalid, below 0.6 confidence, older than 2 s or out of reach.

## IODD mapping (read from the XML at startup)
| Data | Name | Bit offset / index |
|---|---|---|
| ProcessDataIn | PartGripped, GripperOpen, GripperClosed | bits 0, 1, 2 |
| ProcessDataOut | CmdClose, CmdOpen | bits 0, 1 |
| Parameter | GrippingForce (rw, default 50) | index 64 |
| Parameter | CycleCounter (ro) | index 65 |

## MQTT topics (broker is local to the container)
| Topic | Payload |
|---|---|
| gripper/cmd | `{"CmdClose":true}` or `{"CmdOpen":true}` (not retained) |
| gripper/status | `{"PartGripped":..,"GripperOpen":..,"GripperClosed":..,"raw":byte}` (retained) |
| gripper/param/NAME | integer (retained) |
| gripper/param/NAME/set | integer; `rw` parameters only |
| gripper/error | reason a request was rejected |
| gripper/sim | `"ok"`, `"miss"` or `"drop"` (test hook) |
| pick_place/state | current state (retained) |

## Testing edge cases

    SCENARIO=miss_once docker compose up --build   # miss, then successful retry
    SCENARIO=drop docker compose up --build        # drop while carried, then retry
    SCENARIO=miss docker compose up --build        # all grasps miss, exit code 1

A successful run ends with `STATE DONE` and `exited with code 0`.

To test the gripper by hand:

    docker compose run --rm app bash -c "mosquitto -d; python3 gripper_node.py & sleep 2; exec bash"

Then, inside the container:

    mosquitto_sub -v -t 'gripper/#' &
    mosquitto_pub -t gripper/cmd -m '{"CmdClose":true,"CmdOpen":true}'   # rejected
    mosquitto_pub -t gripper/param/CycleCounter/set -m 5                 # rejected
    mosquitto_pub -t gripper/param/GrippingForce/set -m 70               # accepted

## Test results (one run per scenario)
| Scenario | Expected result | Success |
|---|---|---|
| Normal cycle | completes, exit code 0 | 100% |
| One missed grasp | retries and completes | 100% |
| Part dropped in transport | stops, retries and completes | 100% |
| Every grasp missed | FAILED after 3 attempts, exit code 1 | 100% |

Overall: 4 of 4 scenarios met their expected results.

## Assumptions and limitations
- GrippingForce is limited to 0-100 (%); the IODD gives no range.
- A held part stops the fingers early, so PartGripped=1 and GripperClosed=0.
- The factory-reset SystemCommand is not implemented.
- Fingertips are assumed 0.15 m from the arm flange.
- No physics or collision-aware planning. One pick and one place position tested.
- No web UI.

## Additional files
Dockerfile, docker-compose.yml and run.sh give a one-command run and clean exit.
git_history.txt records the git history for submission.
