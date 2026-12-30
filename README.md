# cnc_manager

The node between everything that wants to move the CNC (GUI, handwheel, other ROS nodes) and
`grbl_ros`. It offers `/cnc/*` in SI units and checks state, homing and soft limits before anything
goes to the machine.

```bash
ros2 launch cnc_manager cnc.launch.py                # simulator, no hardware
ros2 launch cnc_manager cnc.launch.py fake:=false    # the real machine
```

## Programs

`/cnc/start_program` streams a G-code file: each line follows as soon as GRBL has accepted the one
before, so the machine does not stop between two lines. `line` in `/cnc/status` is the line sent; the
machine is up to a full planner (about 15 moves) behind. One line takes roughly 20 to 40 ms through
ROS 2, so moves much shorter than 0.5 mm at 800 mm/min can still make it hesitate.

For comparison, the old behaviour (standstill after every line) can be switched on while running:

```bash
ros2 param set /cnc_manager stream_program false
```

It needs the branch `feature/program-streaming` (field `no_wait`) of `grbl_msgs` and `grbl_ros`.

## Leading the machine from your own node (tracking)

For reactive moves, where the target changes while the machine is moving. For a single move to a
fixed pose use the action `/cnc/move_to`.

| Interface | Type | Purpose |
|---|---|---|
| `/cnc/target_pose` | topic, `geometry_msgs/PoseStamped` | Where the tool should go, in m. The newest message wins |
| `/cnc/tracking` | service, `std_srvs/SetBool` | Switch the mode on or off |
| `/cnc/status` | topic, `std_msgs/String` (JSON) | `state` is `TRACKING` while the mode is on; `message` says why a target was ignored |

1. Home the machine; it must be `IDLE`.
2. Start publishing targets, at least 5 per second (20 to 50 are typical), also when the target
   does not change.
3. Call `/cnc/tracking` with `true`. The machine moves to the newest target and waits there for the
   next one.
4. Call it with `false` to end.

Rules:

- `frame_id` is `base_link` (machine coordinates) or any frame that tf connects to it. Only the
  position counts, the orientation is ignored (3 axes).
- **Watchdog:** without a message for 0.5 s the machine stops and the mode ends.
- A target outside the soft limits is ignored; the machine stays with the last valid one.
- Everything else (jog, MDI, programs, `move_to`, …) is refused meanwhile. `/cnc/pause` and
  `/cnc/resume` work; after a resume the machine goes to the newest target.
- After `/cnc/stop` the mode stays off, even if targets still arrive.
- The machine moves in straight lines with `track_feed_mm_min` and does not avoid obstacles.

How fast it reacts is set by `track_queue_s` in `config/ttc450.yaml`: that much motion is always
queued in GRBL and cannot be changed any more. With a target that moves slower than
`track_feed_mm_min` the machine catches up and waits in turn; a lower feed makes that smoother.

Try it in the simulator, after homing:

```bash
ros2 topic pub -r 20 /cnc/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_link}, pose: {position: {x: 0.05, y: 0.05, z: -0.01}}}"
ros2 service call /cnc/tracking std_srvs/srv/SetBool "{data: true}"     # in a second terminal
```

## Tests

```bash
python3 -m pytest test              # logic and code style, no ROS nodes needed
python3 test/check_tracking.py      # whole stack in the simulator, see the file header
python3 test/check_program.py       # program streaming, the same way
```
