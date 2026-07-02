# PedroPathing tuning guide for this robot

This repo is already wired to PedroPathing. Your job now is to tune it in the
same order Pedro expects.

Do not tune auto first. Tune the robot, prove the tests, then run auto.

## Where the code is

- Pedro constants: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/Constants.java`
- Pedro tuning opmodes: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/Tuning.java`
- Safe drive check: `Pedro Drive Check`
- Auto template: `Pedro Perfect Auto`

## Current setup

Motor names:

- left front: `flDrive`
- right front: `frDrive`
- left rear: `blDrive`
- right rear: `brDrive`

Motor directions in Pedro:

- left front: reverse
- left rear: reverse
- right front: forward
- right rear: forward

That matches the old working teleop drivetrain. If normal teleop drives
forward, strafes right, and turns clockwise correctly, the motor direction part
is done.

Encoder directions are separate. Teleop being correct does not prove encoder
directions are correct.

Current encoder directions:

- left front: reverse
- left rear: reverse
- right front: forward
- right rear: forward

Keep these only if the Pedro localization tests below count the correct
direction.

## Tile versus FTC foam

Use tile only for slow safety checks and basic localization practice.

Final tuning should be done on the same foam field surface you will compete on.
Velocity, braking, zero-power acceleration, and PID behavior all depend on wheel
grip and slide. Tile can make the robot slip differently, so tile numbers are
not final numbers.

If you only have tile right now, do:

1. `Pedro Drive Check`
2. forward/lateral/turn localization tuning
3. `Localization Test`
4. a slow `Line Test`

Then redo velocity, braking, PID, and final auto testing on foam.

## Step 1: wheels-up drive safety

Put the robot on blocks.

Run `Pedro Drive Check`.

Use slow mode with left bumper.

Check these:

1. Left stick forward: wheels should make the robot drive forward.
2. Left stick right: wheels should make the robot strafe right.
3. Right stick right: wheels should make the robot turn clockwise.

If all three are correct, stop touching motor directions.

If one is wrong, fix the motor directions in `createDriveConstants()`.

## Step 2: encoder direction check

Robot on the floor. Do not power-drive it. Push it by hand.

Run `Tuning`, then go to localization.

Use `Localization Test`.

Push the robot:

1. Forward about 12 inches. Pose X should increase.
2. Left about 12 inches. Pose Y should increase.
3. Counterclockwise. Heading should increase.

If a value goes negative when it should go positive, flip that encoder direction
in `createDriveEncoderConstants()`.

Do not continue tuning until this is correct.

## Step 3: drive encoder localization tuning

This is the most important part. Pedro is learning how encoder ticks become
inches.

Run each test three times and average the multiplier if the numbers are close.
If one run is weird, throw it away and repeat.

### 3A: Forward Tuner

Run:

`Tuning` -> `Localization` -> `Forward Tuner`

Press start.

Push the robot forward exactly 48 inches.

Look at driver station telemetry:

- `Forward distance moved`
- `FORWARD_TICKS_TO_INCHES`

Copy `FORWARD_TICKS_TO_INCHES` into `Constants.FORWARD_TICKS_TO_INCHES`.

### 3B: Lateral Tuner

Run:

`Tuning` -> `Localization` -> `Lateral Tuner`

Press start.

Push the robot left exactly 48 inches.

Look at driver station telemetry:

- `Lateral distance moved`
- `STRAFE_TICKS_TO_INCHES`

Copy `STRAFE_TICKS_TO_INCHES` into `Constants.STRAFE_TICKS_TO_INCHES`.

If the distance is negative when you push left, stop and fix encoder direction
first.

### 3C: Turn Tuner

Run:

`Tuning` -> `Localization` -> `Turn Tuner`

Press start.

Rotate the robot counterclockwise exactly one full turn.

Look at driver station telemetry:

- `Total angle`
- `TURN_TICKS_TO_INCHES`

Copy `TURN_TICKS_TO_INCHES` into `Constants.TURN_TICKS_TO_INCHES`.

### 3D: Localization Test

Run:

`Tuning` -> `Localization` -> `Localization Test`

Drive and push the robot around.

The pose should make sense:

- forward changes X
- left changes Y
- counterclockwise changes heading positive
- returning to the start should return close to the starting pose

If this is bad, do not tune velocity yet. Fix localization first.

## Step 4: velocity tuning

Do this on foam if possible.

The robot will move under power, so clear the area.

### 4A: Forward Velocity Tuner

Run:

`Tuning` -> `Automatic` -> `Forward Velocity Tuner`

The robot drives forward and reports velocity.

Copy the final velocity into `Constants.X_VELOCITY_IN_PER_SEC`.

### 4B: Lateral Velocity Tuner

Run:

`Tuning` -> `Automatic` -> `Lateral Velocity Tuner`

The robot strafes and reports velocity.

Copy the final velocity into `Constants.Y_VELOCITY_IN_PER_SEC`.

## Step 5: heading tuning

Run:

`Tuning` -> `Manual` -> `Heading Tuner`

The robot is supposed to stay in place. Turn the robot by hand and watch it
correct back to its starting heading.

Tune `HEADING_P`, `HEADING_I`, `HEADING_D`, and `HEADING_F`.

Simple rules:

- If it corrects too slowly, raise `HEADING_P`.
- If it shakes back and forth, lower `HEADING_P`.
- Leave `HEADING_I` at `0` unless you know exactly why you need it.
- Add a little `HEADING_D` only if it overshoots.
- `HEADING_F` is minimum turning power. Too low means it sticks. Too high means
  it jitters.

When it snaps back without shaking, copy the final values into `Constants.java`.

## Step 6: choose the drive algorithm

Pedro gives two choices.

Use predictive braking first. It is the simpler path for this robot.

### Option A: predictive braking

Set:

`USE_PREDICTIVE_BRAKING = true`

Run:

`Tuning` -> `Automatic` -> `Predictive Braking Tuner`

Copy the reported braking values into:

- `PREDICTIVE_BRAKING_P`
- `PREDICTIVE_BRAKING_D`
- `PREDICTIVE_BRAKING_FEED_FORWARD`

Then run `Line Test` and adjust `PREDICTIVE_BRAKING_P`.

Simple rules:

- If the robot stops short and feels weak, raise P a little.
- If the robot jitters at the end, lower P.
- If it overshoots a lot, redo localization and velocity before blaming P.

### Option B: classic PIDF

Only use this if predictive braking is not behaving well.

Set:

`USE_PREDICTIVE_BRAKING = false`

Run these automatic tuners:

1. `Forward Zero Power Acceleration Tuner`
2. `Lateral Zero Power Acceleration Tuner`

Copy results into:

- `FORWARD_ZERO_POWER_ACCELERATION`
- `LATERAL_ZERO_POWER_ACCELERATION`

Then manually tune:

- `TRANSLATIONAL_*`
- `DRIVE_*`

Simple rules:

- Translational fixes sideways/position error.
- Drive fixes forward/back path-following power.
- More P means stronger correction.
- Too much P means shaking or overshoot.
- D calms overshoot.
- I usually stays `0`.

## Step 7: Pedro tests

Run these from `Tuning` -> `Tests`.

### Line Test

This is the first real proof.

The robot drives 48 inches forward and back.

Pass:

- it goes mostly straight
- it stops close to the start
- it does not shake hard at the end

Fail:

- curves sideways: localization or drivetrain direction problem
- overshoots badly: braking/PID problem
- pose is wrong afterward: localization problem

### Triangle Test

This proves straight path interpolation.

Pass:

- it reaches each corner cleanly
- corners are repeatable

Fail:

- misses corners: translational/drive tuning is weak
- shakes at corners: correction is too aggressive

### Circle Test

This proves curved path following.

Pass:

- it follows the circle smoothly
- heading faces the center

Fail:

- cuts inside/outside heavily: velocity/braking/PID problem
- heading points wrong: heading tuning problem

## Step 8: make the auto real

Open `Constants.AutoPoses`.

Set these to real field coordinates:

- `START`
- `SAFE_LINE`
- `CENTER_FIELD`
- `SHOOTING_POSE`
- `PARK`

Pedro uses inches. Keep your coordinates consistent.

For the first auto test:

1. Disable mechanisms in `PedroPerfectAuto`.
2. Set `AUTO_MAX_POWER = 0.35`.
3. Run only the path.
4. Watch where it actually stops.
5. Fix poses or tuning.

Only after the path works:

1. Enable intake if needed.
2. Enable shooter spin-up.
3. Add turret/aiming behavior.
4. Raise `AUTO_MAX_POWER` slowly.

Do not tune mechanisms and pathing at the same time. If the robot misses, you
need to know whether the path missed or the mechanism missed.

## Exact order to follow right now

1. Run `Pedro Drive Check` on blocks.
2. Run `Localization Test` and push by hand.
3. Run `Forward Tuner`, copy `FORWARD_TICKS_TO_INCHES`.
4. Run `Lateral Tuner`, copy `STRAFE_TICKS_TO_INCHES`.
5. Run `Turn Tuner`, copy `TURN_TICKS_TO_INCHES`.
6. Run `Localization Test` again.
7. If on tile, stop final tuning here.
8. On foam, run velocity tuners.
9. Tune heading.
10. Tune predictive braking.
11. Run `Line Test`.
12. Run `Triangle Test`.
13. Run `Circle Test`.
14. Run `Pedro Perfect Auto` at low power with mechanisms off.
15. Add mechanisms back one at a time.

## What numbers to send me

After you run the tuners, send me these:

```text
FORWARD_TICKS_TO_INCHES =
STRAFE_TICKS_TO_INCHES =
TURN_TICKS_TO_INCHES =
X_VELOCITY_IN_PER_SEC =
Y_VELOCITY_IN_PER_SEC =
HEADING_P =
HEADING_D =
PREDICTIVE_BRAKING_P =
PREDICTIVE_BRAKING_D =
PREDICTIVE_BRAKING_FEED_FORWARD =
```

Also tell me:

- tile or foam
- battery voltage
- whether the robot overshoots, undershoots, shakes, or curves
- how far off it is in inches after `Line Test`

With those, the constants can be tightened instead of guessed.

## Official references

- Pedro tuning overview: https://pedropathing.com/docs/pathing/tuning
- Pedro drive encoder localization: https://pedropathing.com/docs/pathing/tuning/localization/drive-encoder
- Pedro velocity tuners: https://pedropathing.com/docs/pathing/tuning/velocity
- Pedro heading tuner: https://pedropathing.com/docs/pathing/tuning/heading
- Pedro predictive braking: https://pedropathing.com/docs/pathing/tuning/drive-algorithm/predictive/configuration
- Pedro zero power acceleration: https://pedropathing.com/docs/pathing/tuning/drive-algorithm/pidfs/zero-power-accel
- Pedro PIDF tuning overview: https://pedropathing.com/docs/pathing/tuning/drive-algorithm/pidfs/tuning
- Pedro tests: https://pedropathing.com/docs/pathing/tuning/tests
- FIRST playing field resources: https://ftc-docs.firstinspires.org/en/latest/game_specific_resources/playing_field_resources/playing_field_resources.html
- FIRST field coordinate system: https://ftc-docs.firstinspires.org/en/latest/game_specific_resources/field_coordinate_system/field-coordinate-system.html
