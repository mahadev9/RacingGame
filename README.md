# RacingGame

GT3 sim racing prototype on a Red Bull Ring layout (Unreal Engine 5.9).

## Controls
W/S throttle and brake, A/D steer, Q/E shift, M auto/manual, T traction control, B ABS,
C camera, R recover, Backspace restart, Space handbrake, P autopilot. Gamepads work too.

## Where things are
- `Source/RacingGame/GT3Physics.*`: car model at 1000 Hz. Setup values are in `FGT3Setup`.
- `Source/RacingGame/RingTrack.*`: track data used by physics and timing.
- `Tools/build_world.py`: regenerates the track, placeholder car, lighting and level (run in the editor).
- `GT3TestLibrary`: `unreal.GT3TestLibrary.run_physics_report()` checks performance and runs a test lap.

Car figures are estimates, apart from the engine size, torque and six-speed gearbox.

## Data credits
Track centreline © OpenStreetMap contributors (ODbL). Elevation from EU-DEM (Copernicus).
