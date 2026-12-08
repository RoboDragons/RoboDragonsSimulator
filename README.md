# RoboDragons SSL Simulator

Java 25 / Gradle simulator for RoboCup SSL (field, robot, ball dimensions follow the official rules).
Math: Apache Commons Math 3. Protocol: the attached protobuf files (`src/main/proto`). The referee/GC layer is intentionally not implemented.

```
./gradlew run                         # 3D viewer (OpenGL 3.3) + network, Div B
./gradlew run --args="--division A --robots 11"
./gradlew run --args="--headless"
./gradlew test
```

## Network (UDP)
| purpose | address |
|---|---|
| vision (SSL_WrapperPacket: detection per camera 60 Hz, geometry 1 Hz) | multicast 224.5.23.2:10020 |
| simulator control (SimulatorCommand -> SimulatorResponse) | 10300 |
| blue / yellow robot control (RobotControl -> RobotControlResponse) | 10301 / 10302 |
| legacy grSim packets | 20011 |
| synchronous mode (SimulationSyncRequest -> Response; robot_control is applied to blue, `--sync-port`) | 10400 |

## Design (package `ssl.sim`)
- `physics`: `RigidBody2D`, `ConvexPolygon`, `Collisions` (SAT, circle-polygon)
- `ball.Ball`: 3D position + spin; ground Coulomb friction on contact-point slip gives slide -> roll, backspin, chip bounces. `BallContacts`: spring-damper + friction contact incl. spin.
- `robot.Robot` = rigid body + components (`RobotComponent`): `OmniDrive` (4x `OmniWheel`: DC motor, gearbox, PI speed control, traction along drive direction, rollers modelled as lateral sliding), `Kicker` (straight/chip, capacitor model), `Dribbler` (rubber roller with own motor; 3D contact normal, friction on full slip velocity incl. ball spin, reaction on robot and roller load torque). `RobotShape`: D-shaped hull plus dribbler notch so the ball sits ~20 % inside the hull.
- `vision.Camera`/`VisionSystem`: pinhole cameras with calibration, noise, latency. `core.World`/`Simulator`: world stepping (0.5 ms), real-time thread.
- `net`: protobuf conversion and UDP servers. `viewer`: LWJGL OpenGL 3.3 viewer (low-poly, one shader).

Viewer keys: mouse orbit/pan/zoom, right click on a robot removes it, 1-4 camera presets, V cameras, Space pause, [ ] speed, Tab/T select robot,
M manual drive (W/S/A/D/Q/E, Shift fast, R dribbler, F kick, C chip), B ball to centre.
`--screenshot file.png` saves a frame and exits.

Known simplifications: dribbler retention depends on acceleration (a held ball is lost beyond roughly 1-2 m/s^2 backwards),
`by_force` teleports unsupported, marker patterns approximate.

## Configuration (Gson / JSON)
`--config sim.json` loads settings; CLI options override them. `--write-default-config sim.json` writes every default.
Any subset of keys is valid, e.g.
```json
{ "division": "A", "cameras": { "count": 3, "height": 5.5 }, "robot": { "mass": 2.2 }, "network": { "visionPort": 10006 } }
```
Sections: `division`, `robotsPerTeam`, `cameras` (count, height, focalLengthPx, image size, noise, latency, overlap),
`robot` (all `RobotSpecs` incl. dribbler/kicker geometry), `ball` (`Ball.Params`), `network` (ports/addresses).
Cameras default to **2 for Division A, 1 for Division B, 6 m high**, tiled along the field length with auto-fitted focal length.

## Device colours in the viewer
Geometry of roller and kicker plate is read from the `Dribbler` / `Kicker` objects (so config changes show up).
Roller: grey = off, green = spinning, orange = spinning and touching the ball (white stripe shows rotation).
Kicker plate: teal (brightness = capacitor charge), orange = kick pending, red + pushed out = just fired.
Wheels: purple, brighter when faster. `--demo` runs a scripted dribble + kick of blue 0 (see docs/viewer-dribbler.png).

## Ball handling model (dribbler / chipper / kicker)
Layout (all derived in `RobotSpecs`, robot frame x forward, z up) for the held ball:
- the held ball centre sits at `compressedHoldX() = centerToDribbler + R(1 - 2*ballCoverage)`: **20 % of its diameter is inside the convex hull when seen from above** (`maxTopViewCoverage()`);
- the **roller is above the kick devices**: it touches the ball behind/above the centre (`rollerContactAngleDeg`, default 43 deg);
- the **chipper plate** (ramp) touches it behind/below the centre (`chipperContactAngleDeg`, 30 deg), the straight kicker plate sits at centre height between them;
- `validateLayout()` checks the 20 % rule (roller extended and retracted), that with the roller retracted no device sticks out of the front face, that the extended roller stays within the robot diameter and that the roller is above chipper and kicker.

Physics: roller, chipper plate and ground are separate penalty contacts with Coulomb friction on the full slip (spin included).
- **3-point hold** (roller + chipper + ground) and **2-point hold** (`chipperEnabled: false`, roller + ground) both come out of the simulation, and `DribblerStatics` solves the same static force balance analytically
  (3 point: Nr, Nc, Ng with sliding contacts; 2 point: roller sticks, unknowns Nr, Fr, Ng, check Fr <= mu*Nr). `--dribble-statics` prints both; `DribbleTest` checks that simulated normal forces and hold position match.
- **Ball between two dribblers** (two robots contesting the ball head on): the simultaneous contacts share the ball's inertia (each takes only a `1/N` share of the slip /
  damping correction per step, `BallContacts` / `Ball.sharedContacts`), and the friction limit uses the elastic part of the normal force only. The opposing rollers then cancel:
  the ball hardly spins (mean of the roller surface speeds) or slips on one roller and stays put, instead of flipping its spin every step and being thrown out. `FaceOffTest` checks this.
- **Pushing < holding**: a robot commanded to stand still resists a push with the wheel grip (`erWheelAccelHold` for ER_FORCE, `wheelMuTraction` for MOTOR), whereas a robot can only push
  with its speed-up limit (`erWheelAccelSpeedup`; MOTOR: `wheelPushRatio` of the grip), so a robot that stays put is not pushed away.
- **No sideways force from a squeezed ball**: while two robots touch the ball at the same time (`Ball.isContested`), the ball can slip sideways on the rollers, so each robot only feels the contact force along its own axis on its
  centre line (`Robot.applyBallReaction`; dribbler, side catches, kicker, chipper). A slightly offset pair (up to 1 cm, 1 m/s each) then neither spins nor slides past; the drive controllers are unchanged.
- Ball-wall friction: `ball.muWall` (default 0.05) so that a spinning dribbler can pull a ball off a wall.

## Roller damper (`robot.rollerDamperEnabled`, default on)
The roller can retract rearwards on a spring (preload `rollerPreload`, `rollerSpringK`), damper (`rollerDampingC`) and stroke (`rollerStroke`).
The extended roller sticks a few millimetres out of the flat front face and is then the front of the convex hull; the hull shrinks as the roller retracts, so the 20 % rule holds in both positions. With the roller extended the ball is first touched further out, and the pull of the running roller draws it in until it rests against the chipper plate (soft spring, a few millimetres of stroke). The chipper plate (tip about 1 mm above the ground) and the kicker plate are placed for that retracted position.
Comparison (spin in place, curves, pass reception, reversing): `./gradlew test --tests "*DamperStudy*" -Dstudy=true -i`.

## Velocity tracking study
`./gradlew test --tests "*TrackingStudy*" -Dstudy=true` writes CSVs to `build/study`, `python tools/plot_tracking.py` plots them to `docs/tracking_*.png` (steps with default limits, raw steps without limiter, frequency response).

## Vision latency
`cameras.latencySeconds` is a real delay: a frame captured at t is published at t + latency (default 0). Note: the RoboDragonsCafe server's velocity control degrades quickly with
latency in this simulator (see docs/server_investigation/ and `tools/` notes): 0 ms is stable, 20 ms already causes saturated command chatter.
`network.replyToRobotControl` (default true) switches the RobotControlResponse feedback off. `--telemetry DIR` logs received commands and robot states as CSV.

## Network interface
Without `network.networkInterface` / `--interface` the simulator now picks the local LAN interface (up, multicast, non-loopback, non-virtual, site-local IPv4) for the multicast vision stream and prints it at start-up.
FORCE_START study (server driven through its game AI, both teams): `docs/server_investigation/force_start_blue1.png`.

## ER-Force compatible response (default)
The default robot drive model `robot.driveModel = "ER_FORCE"` reproduces the closed-loop response of the framework's `simulator-cli` (ER-Force `SimRobot`):
body acceleration `(v_cmd - v) / tau` with tau = 5 ms / ln 2 (half the error per 5 ms), limited through the wheel coupling of the 2014 generation
(35 / 30 rev/s^2 -> 7.6 m/s^2 forward, 6.5 m/s^2 sideways, 70 rad/s^2 rotation), a command timeout of 0.1 s after which the robot coasts with damping (0.7 / 0.8).
`"MOTOR"` keeps the wheel-level model (DC motor + PI + traction).
`realism` (default "Realistic", also `--realism`) applies the ER-Force realism presets: vision delay 35 ms, vision every 15 ms, position/orientation noise, detection dropouts,
robot command loss, command delay and robot rotation error (Realistic: 1.3 mm / 10 mrad / 3 % loss / 0.5). JSON fields override the preset.
Realistic also hides the ball from a camera while a robot or a wall is in the line of sight to its centre (`cameras.ballOcclusion`).
In every preset an airborne ball is reported where the line of sight from the camera meets the field (at the height of a resting ball's centre), so each camera reports its own position.
Clients must re-send commands (< 0.1 s), as with ER-Force. Comparison with the old model: docs/server_investigation/force_start_er_model.png

[ER-Force Open Source](https://github.com/robotics-erlangen/framework)

## Kicking (metal plate with friction)
A kick is a short stroke of the kicker plate (`kickerStroke` 20 mm, uniform acceleration to the plate speed) that pushes the ball through a penalty contact with
Coulomb friction between the metal plate and the ball (`kickerFriction` 0.4) on the full contact-point slip, spin included. The backspin of a spinning dribbler is largely wiped out
while the plate pushes (impulse limit: mu * m * v * R / I, i.e. about 230 rad/s of a 380 rad/s backspin at a 5 m/s kick; the remainder decays on the ground).
Chip kicks move a ramp along the commanded elevation. Ball speeds match the command (2 / 4 / 6 m/s -> 1.9 / 3.9 / 6.0 m/s). See `KickTest`.

## config.json (network settings)

`config.json` in the working directory is loaded automatically when `--config` is not given; it is created on first start if it does not exist (and is git-ignored, so local changes stay local). The generated file only
contains the `network` section (the vision multicast address/port, control/blue/yellow/grSim/sync ports,
`networkInterface` as IP or interface name — `null` selects the local LAN interface automatically — `syncTeam`,
`replyToRobotControl`). Any other `SimConfig` field can be added to the same file; entries that are left out keep
their defaults (and the realism preset values). `robotCommandLoss` / `commandDelaySeconds` are not in the file on
purpose: they come from the `realism` preset unless you add them. CLI options (`--interface`, `--vision-port`, ...)
override the file.

## robot_specs.yaml (robot parameters and materials)

`robot_specs.yaml` in the working directory (or `--robot-specs FILE`) is loaded after `config.json` and overrides its
`robot` section. It is created on first start with every `RobotSpecs` value (geometry, drive model, wheel/limit values,
dribbler/chipper/kicker geometry) and the ball contact materials `dribblerMaterial` (roller rubber), `chipperMaterial`,
`kickerMaterial` and `bodyMaterial`, each `{stiffness [N/m], dampingRatio, mu}`. Every parameter is preceded by a comment
with its physical meaning and unit; plain angles (`wheelAngles`) are in degrees and converted to radians when loaded; angular rates and accelerations stay in rad/s and rad/s^2. Entries can be deleted to fall back to the defaults; unknown keys are rejected.
`rotationError` is not in the file: it comes from the realism preset. The file is read with SnakeYAML, is git-ignored,
and `--write-default-robot-specs FILE` writes a fresh copy.

## ball_params.yaml (ball parameters)

`ball_params.yaml` (or `--ball-params FILE`) works like `robot_specs.yaml`: created on first start with a commented
entry (physical meaning and unit) for every ball parameter (radius, mass, friction, rolling deceleration, restitution,
air drag, wall friction), loaded after `config.json` and git-ignored. `--write-default-ball-params FILE` writes a fresh copy.

## camera_params.yaml (cameras)

`camera_params.yaml` (or `--camera-params FILE`) is created on first start like the other YAML files: commented
parameters (image size, focal length, default height, overlap) and a `positions` list with one entry per camera
(`x`, `y`, `height`, `coverHalfX`, `coverHalfY`, in metres; the generated file contains the automatic layout of the
configured division). Edit or add entries to place the cameras freely; delete `positions` for the automatic layout
(`--cameras N`). The options `--division`, `--cameras` and `--camera-height` ignore the positions in the file.
Noise, drop-outs, latency and capture rate stay in the realism preset. `--write-default-camera-params FILE` writes a fresh copy.

## field_params.yaml (field)

`field_params.yaml` (or `--field-params FILE`) is created on first start with commented values (length, width, goal,
defense area, margins, wall sizes) of the configured division; the default division is now **A**. It follows the 2026
rules for Division A: the margin is 0.3 m along the touch lines and **0.6 m behind the goal lines** (the extra 0.3 m is the
Goal Substitution Area) and the **goal side walls continue to the outer wall** (`goalSideWallsToBoundary`), which
partitions the area behind each goal. Division B keeps 0.3 m on all sides and no partitions. `--division` selects the defaults of
that division and ignores the file; `--write-default-field-params FILE` writes a fresh copy. Cameras and the vision
geometry use the margins (the camera layout covers the whole area up to the outer wall).

## Application icon

The viewer window icon is a screenshot of a blue robot (`src/main/resources/ssl/sim/icon/`: `icon-16..256.png`, `icon-512.png`
and a Windows `icon.ico`, e.g. for a shortcut). A new close-up can be taken with
`--robot-view --screenshot FILE` (camera preset 5) and cropped to a square.

## Side catches of the dribbler

`sideCatchHalfWidth` (robot_specs.yaml) is the half distance between the hull parts beside the dribbler notch that can touch the ball
laterally (default 32.5 mm = the notch; a value >= the robot radius removes them). `src/test/java/ssl/sim/CatchStudy.java`
(`-Dstudy=true`) sweeps it and measures the static holding force and the dynamic limits (spin, sideways step, curves). The ball contact of the catches is `sideCatchMaterial` (friction `mu`); in the model friction there makes the hold worse (see the friction study in the same file).
