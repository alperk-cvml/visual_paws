# mission_planner

Missions in, Nav2 goals out, one at a time. A mission such as "patrol three
places twice, wait five seconds, go back to the start" becomes a list of
goals for Nav2's `navigate_to_pose`. Nav2 drives. This node never publishes
`/cmd_vel`.

```
/mission/command ──► spec.py ──► planning.py ──► executive.py ──► navigate_to_pose
  (JSON, or stop)    language     goals, via      retries, skips     (Nav2)
                                  points               └──► /mission/state
```

## The mission language

```json
{"name": "round", "on_failure": "skip", "retries": 1,
 "tasks": [{"patrol": [[2, 0], [5, 0], [5, 3]], "laps": 2},
           {"wait": 5},
           {"route": [[5, 0], [20, 0, 1.57]]},
           {"return": "start"}]}
```

| Task | |
|---|---|
| `{"goto": <place>}` | one goal |
| `{"route": [<place>, …]}` | the places in this order |
| `{"patrol": [<place>, …], "laps": 2}` | round the loop, ending where it starts |
| `{"return": "start"}` | back to where the mission began |
| `{"wait": 5}` | stand still, seconds |

A place is `[x, y]` or `[x, y, yaw]` in the map frame (metres, radians), or
`"start"`. The other keys are described in `mission_planner/spec.py`. A
command that cannot be understood is refused with a sentence that names the
task and the key.

## What it does on the way

- **Long legs.** Nav2 fails a goal outside its 15 m global costmap at once.
  A leg longer than `max_leg` (5 m) gets via points on the straight line.
- **Walking through.** A via point, and a place without a heading that
  another place follows, counts as reached within its tolerance. The next
  goal then replaces it while the robot walks. Where the way turns by 90 or
  180 degrees the robot slows down to turn, and may stand for a moment.
- **Arrival is checked.** When a goal replaces another one about 0.5 m
  before the robot gets there, Nav2 can report the new one reached while the
  robot stands at the old one, because Nav2 plans only once a second. The
  planner compares its position with the goal and sends it once more. With
  `"tolerance": 0.75` this did not happen in our runs, but places are then
  passed at a larger distance.
- **Failures.** A goal Nav2 gives up is tried again `retries` times. Then
  it is skipped, or the mission ends (`"on_failure": "abort"`).
- **No mission, no work.** The timer and the TF listener exist only while a
  mission runs.

`/mission/state` (JSON, latched) is published on every change: `state`
(`idle`, `waiting`, `running`, `done`, `refused`), the goals with their
status, and at the end the `outcome`: `succeeded`, `partial` (some goals
skipped), `nav_failed` (none reached, or ended by `"abort"`), `canceled` or
`stack_not_ready`.

## Run it

```bash
docker compose -f src/mission_planner/docker-compose.yaml up -d --build   # next to Nav2
ros2 topic pub --once /mission/command std_msgs/msg/String \
  "{data: '{\"tasks\": [{\"route\": [[2, 0], [5, 0], [5, 3], [5, 0], [2, 0]]}]}'}"
ros2 topic echo /mission/state --once --full-length
```

## Ending it on the way

| | The robot |
|---|---|
| `stop` as the command | stops |
| Ctrl-C, `docker stop`, `docker compose down`, an error in this node | stops: the goal is cancelled first |
| `docker kill` (SIGKILL), a crash of the Python interpreter | **walks on to the goal under way** (at most `max_leg`, 5 m) and stops there |

Nobody is left to cancel the goal in the last case. Cancel it by sending
another one, for example from RViz, or stop Nav2.

## Known limits

- When the position stops coming (no TF), Nav2 halts the robot within a
  second but keeps the goal and tries on. The planner does not notice: the
  mission stays `running` until `stop`.
- Laps end at 20.

## Tests

```bash
docker run --rm --network none -v $PWD/src/mission_planner:/p:ro -w /p -e ROS_DOMAIN_ID=77 \
  mission-planner:jazzy bash -lc \
  "source /opt/ros/jazzy/setup.bash && PYTHONPATH=/p:\$PYTHONPATH python3 -m pytest -q -p no:cacheprovider test"
```

`test_node.py` runs the node against a stand-in for Nav2 that walks the
robot's TF to each goal. The other tests need no ROS.
