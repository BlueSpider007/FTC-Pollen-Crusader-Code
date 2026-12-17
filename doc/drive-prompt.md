# Pollen Crusader drive request

The current build uses two rear motors and six chain-driven wheels. The previous two-motor rear grip layout remains selectable during INIT. Start with [the drive guide](drive.md) and [the measurement checklist](../TODO.md).

## Original request

> make the tank drive optimal, use encoder controlled speed on each wheel, dynamically adjust each motors output to match drivers wish, include stuff like pid, and make the robot automatically adjust motor speed to turn as fast and controllable as possible, include all constants in one file, clearly organized and readable, wrap every function in an try except loop, and fix telemetry, include stuff like motor center of gravity, wheelbase sizes, wheel size, and every constant that is needed to gain optimal control. the wheels are all omni wheels facing forwards, make the robot use its side sliding capability to turn effectily under different conditions, like rotate around centre, rotate around one side, rotate around one wheel, all dynamically used to achieve optimal control. also include stuff like gearbox ratios, and make there be a file named drivers wish where driver can adjust keybinds, like what keys manually engage different turning modes, etc etc, also build an example drivers wish config to test, and include a file describing eveything, documentation, and readme need to be fixed and adjusted also include this prompt in some file so we can continue this plan if needed in the future.

## Hardware details

> the motors are rev hd hex motors, currently fitted with the 1 to 4 and 1 to 5 those arent the real values so check the accurate specs from rev, the wheels are 90mm omni wheels, and the centre of gravity is a bit towards the back of the drivebase the drivebase length is the longest c channel length where the motor shafts are placed in the 4th hole from each end and the withdh is the mid sized c channel fitted between the larger ones basically the starter bot frame, if anything is missing include that its needed in constants and mention anything needed in todo file

## Hardware change

> hardware change!!!!!!!!!!!!!! now only two rear wheels drive the robot, and the front are now unpowered and just omnis the rear are crip wheels, change that and make it toggelable

## Current hardware and clarifications

> now we use chain to drive 3 wheels on each side the centre wheels are grip wheels the thinner one and the ones front and back of it are omnis, improve code

> the motors that drive are still the rear two motors

> Same sprocket size on all three axles, 90 mm centre wheels

## Driver controls

> add gear switching mechanics like slow, medium, high(max speed)

## Pivot controls

> bind the pivot around left centre to lb and the right pivot to rb and the straight to lt

The following correction makes LT the centre spin.

> nono lt is pivot around centre

## Control Hub mounting

> the control hub is facing port side to left and top side up

## Simplify controls

> the 4 motor stuff is not needed you can remove those binds remove the practice binds, what are the 6 wheeler binds dublicate

## Assisted crab mode and controls guide

> add sideways crab walk mechanic so it turns a dynamic number of degrees in the direction of the left stick when in crab walk mode and like starts moving sideways to there dynamically adjusting the turning angle and motor speed like when pushed to a lot to the right it turns big and moves fast and also dependent on percision and gear, the crab walk mode is activated by pushing the left joystick down i believe its named l3. make a controls file where all controls are documented and what they do.

## Gearbox change

> the gearboxes are now two 1 to4

Each rear motor now has two nominal 4:1 UltraPlanetary cartridges. See the [updated encoder calculation](drive.md#motor-and-frame-data).

## Continuous crab arcs and steering

> dont make straight drives use arcs to reduce geometrical overlap, add that during sideways movement you can move the robots zero angle using the right stick like turning the tank, and make it that when pushing left stich fully it moves sideways using the arc durning crab walk, not turn fully and drive straight.

## Calibration and tuning

> also make a file where everyhting needing calibration testing, defining, and tutorial how to tune pid values and stuff to be right.

See [CONTROLS.md](../CONTROLS.md) for the current inputs and [CALIBRATION.md](../CALIBRATION.md) for the field procedure.

## Motor control and full speed

> does the crab walk adjust dynamically the sweep angle

> does turning on the pidf runs the motors using run without encoder and uses our own pid so we can get more top speed out, also incude tuning that velocity pid in the files.

> remove the cap on speed, so we can push everything out of the motors

> do you use run without encoder to use our own velocity pid?

See the [motor controller choices](../CALIBRATION.md#motor-velocity-pidf) and [full-speed calculations](drive.md#motor-and-frame-data).

## Drive response, balance and high-speed turning

> is the code using our own velocity pid_

> make the movement code as snappy as possible so the robot accelerates and brakes at max speed and everything is optimized for robot speed and agility.

> the centre of graivty is in between the two rear axles, also turning at high speed makes it slow down a lot

See [launches, stops and fast turns](../CALIBRATION.md#launches-stops-and-fast-turns) and the [drive control loop](drive.md#control-loop).

## Max gear

> what are the acceleration limits in high gear?

> add gear called max that has no limits

See [Max gear](drive.md#max-gear) for the controls, bypassed limits and remaining interlocks.
