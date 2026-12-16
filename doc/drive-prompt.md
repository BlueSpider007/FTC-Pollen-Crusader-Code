# Pollen Crusader drive request

The current build uses two rear motors and six chain-driven wheels. The older layouts remain in the code. Start with [the drive guide](drive.md) and [the measurement checklist](../TODO.md).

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
