# Pollen Crusader controls

Use **gamepad 1** with **Super_OpMode**. The default setup is the six-wheel chain drive, arcade steering and Medium gear.

**Press B to stop driving.** Release B and centre both sticks before resuming. Use **STOP** on the Driver Station to end the OpMode.

## Before driving

1. Connect the gamepad, release the buttons and press **INIT**. Check **Hardware** on the Driver Station.
2. Leave **CHAIN_6WD** selected for the six-wheel robot. During INIT, **X** switches between that build and **REAR_GRIP** for the older two-motor chassis. **Y** has no INIT action.
3. Centre both sticks and press **START**. Wait for **READY**. The hardware choice is now locked. Tap **X** once for Slow while learning the controls.

## Gamepad 1 after START

| Input | What it does | Setting |
| --- | --- | --- |
| Left stick up / down | Drive forward / reverse in arcade | `axis1=-LEFT_Y` |
| Right stick left / right | Steer in arcade or turn around a selected pivot | `axis2=RIGHT_X` |
| Hold **L3** (click the left stick) | Walk sideways in [assisted crab mode](#assisted-crab-mode). Right stick steers the pattern | `CRAB=LEFT_STICK` |
| Hold **LT** | Spin about the centre of the middle axle | `CENTER=LEFT_TRIGGER` |
| Hold **LB** | Stop the left chain and pivot around the left middle tyre | `LEFT_SIDE=LEFT_BUMPER` |
| Hold **RB** | Stop the right chain and pivot around the right middle tyre | `RIGHT_SIDE=RIGHT_BUMPER` |
| Hold **D-pad down** | Steer continuously without automatic pivot selection | `ARC=DPAD_DOWN` |
| Hold **A** | Reduce travel and turning speed to 36% of the selected gear’s range | `precision=A` |
| Tap **X** | Shift down one gear | `gearDown=X` |
| Tap **Y** | Shift up one gear, including High to Max | `gearUp=Y` |
| Press **B** | Immediately request zero speed on both motors | `stop=B` |

**Free buttons** include D-pad left, up and right, RT and R3 (right stick click). The former D-pad left and up commands duplicated LB on the chain drive. D-pad right and RT duplicated RB. Each chain sets the speed of three linked wheels together.

## Assisted crab mode

1. **Press and hold L3** by clicking the left stick in. The direction the robot faces becomes the starting zero. The same three axes work in both layouts.
2. **Push the left stick left or right.** The robot drives a forward arc with its nose swinging towards that side. It then reverses through an arc with the nose swinging the other way. Both passes carry the robot towards the requested side. Keep holding to repeat.
3. **Steer with right stick X** to rotate the zero angle while the arcs continue. Right turns the pattern clockwise, left turns it counterclockwise. Let go of the right stick to keep the new zero. This also changes which direction counts as sideways.
4. **Centre both sticks to stop.** The robot stays at its current angle. Holding L3 keeps the steered zero through the stop. Releasing L3 resumes the ordinary layout immediately, including any stick still displaced. Hold L3 again to start from the new facing direction.

| While holding L3 | Response |
| --- | --- |
| Left stick halfway left or right | Smaller, slower arcs. The current stick curve gives about 28° of target swing either side of zero. |
| Left stick fully left or right | Continuous arcs up to ±45° around zero, with alternating forward and reverse travel. |
| Left stick diagonally | Add forward or reverse travel to the sideways arcs. |
| Left stick straight up / down | Drive forward / reverse along the current zero heading. |
| Right stick left / right | Rotate zero while moving, or turn the robot if the left stick is centred. |
| Right stick up / down | No drive action in crab. Centre it too when arming. |
| A, X, Y | Precision and gears still work. Lower speeds shorten and slow the passes. |

![A simulated full-right crab walk. The axle midpoint moves to the right over three forward and reverse cycles. Arrows show where the nose points.](doc/crab-path.svg)

The sweep slows when the nose trails the moving target by more than 9°. The grip tyres and linked chains cannot strafe at a fixed heading. **Leave space in front, behind and on both sides.** Both ends swing even if the middle of the robot stays close to a line. Test in Slow first and measure the [actual swept area](CALIBRATION.md#crab-walk-and-clearance).

On the Driver Station, **Crab** shows sideways demand, zero and progress through the cycle. **Heading deg** shows the moving goal, measured angle and tracking error. All headings are relative to the start of this L3 hold. Phase 0–180° is the forward part of the sideways pattern, 180–360° the reverse part. The IMU supplies heading changes when available. The encoder fallback can drift if the wheels slip.

## Steering and pivots

**AUTO** is the default when you hold no mode button. Near zero forward speed, a turn request can select a centre spin. Near a stationary inside chain, it can select a side pivot. Otherwise the robot follows an arc. Hold D-pad down to keep continuous control of the arc.

**Fast corners in Slow through High.** Hold the left stick forward and use right X for a wide, fast turn. Steering uses the turn rate available at the current speed. The outside chain can keep pulling at full power while the inside chain slows. Ease off the left stick for a tighter radius. In a rolling turn, **Arc** shows the yaw limit and estimated sideways acceleration at the axle. Use a manual pivot for a tight change of direction.

**Manual pivots** use LT, LB or RB. Squeeze LT at least halfway to engage it. Hold one button and steer to choose how fast and in which direction to turn. A pivot ignores the common forward input. For example, steer right while holding RB to drive the left chain forward and stop the right chain. Centre the sticks before releasing the pivot if you want to stop. On `REAR_GRIP`, the same three buttons select the rear axle midpoint or the corresponding rear tyre.

**Optional tank layout** uses each vertical stick to drive its own side. Push both equally to drive straight, move them in opposite directions to spin, or centre one stick to stop that side. The difference between the two sticks controls manual pivots. All buttons keep the same functions, including L3.

## Speed and stopping

| Gear | Share of nominal speed | Nominal full stick | With A held |
| --- | ---: | ---: | ---: |
| Slow | 35% | 0.76 m/s | 0.27 m/s |
| Medium (default) | 65% | 1.40 m/s | 0.51 m/s |
| High | 100% | 2.16 m/s | 0.78 m/s |
| **Max** | **100% with immediate response** | 2.16 m/s | 0.78 m/s |

**Max gear** is one tap of **Y** above High. From the default Medium, tap **Y**, release, then tap **Y** again. The display reads **MAX DIRECT**. Tap **X** to return to High.

- Max sends the requested wheel speeds on the next control update. It skips acceleration, deceleration, chain take-up, balance, roller, yaw and lateral acceleration limits. Hold A to reduce the request to 36%. Response stays direct.
- Use small steering inputs. At full forward and full right, AUTO can stop the right chain and drive the left at full power. LT can request full opposite wheel speeds. High is useful for wide turns at speed.
- Both encoders, velocity PIDF, the chain reversal brake, B and fault stops stay active. L3 keeps the alternating arc pattern. [Test Max](CALIBRATION.md#testing-max) with space for the chassis to swing.

**To request maximum straight speed**, select High or Max, release A and the pivot and L3 controls, centre the steering and push fully forward or back. In tank layout, move both sticks together. With software PIDF the target can rise above 2,800 ticks/s when both chains can keep up. Full throttle can also use spare speed during a rolling turn. Easing off or pressing A changes the target immediately in Max. Slow through High use the usual ramp.

**Braking.** Neutral and B request zero power immediately. A hard reversal brakes first. The controller waits for the chains to slow before driving them the other way. A full straight reversal waits for both chains together. Allow for the robot to keep rolling while it brakes.

The Driver Station shows a **nominal** speed next to the gear. **Speed** gives the measured forward speed. **Power** shows the software controller’s left and right outputs. **FULL** means that side has no extra power available. If one side falls behind at full power, the controller can ease off the other side to keep the requested turn. Start in Slow with A and allow extra room to stop.

No button changes the [velocity controller](CALIBRATION.md#motor-velocity-pidf). Each motor keeps its two nominal 4:1 cartridges in every gear. The [gearbox and encoder calculations](doc/drive.md#motor-and-frame-data) give about 366.73 counts per turn of a 90 mm wheel with the current 1:1 chains.

Release both shift buttons between taps. Holding a button gives one shift. Pressing X and Y together leaves the gear unchanged. Shifting stops at either end of the range. Entering Max applies the current sticks immediately. Neutral and B preserve the selected gear. Restarting the OpMode restores the configured starting gear.

- Use only one of **L3**, **LT**, **LB**, **RB** and **D-pad down** at a time. Two mode buttons together produce **CONFLICT** and brake the drive. Release both and centre the sticks.
- **B** takes priority over every driving mode. After a disconnect, reconnect gamepad 1 and centre the sticks. For **LOOP_GAP**, centre the sticks and investigate repeated delays.
- For **DRIVE STOPPED**, press Driver Station **STOP**, resolve the displayed fault and initialize again.

## Remapping

Edit [drivers-wish.properties](TeamCode/src/main/assets/drivers-wish.properties), then rebuild and deploy. The [tank example](doc/drivers-wish.example.properties) is an offline template. Copy its settings into the live file to change to two-stick tank control.

- Set `layout` to `ARCADE` or `TANK`. Choose distinct axes from `LEFT_X`, `LEFT_Y`, `RIGHT_X` and `RIGHT_Y`. Prefix an axis with `-` to reverse it. Crab uses physical left X/Y and right X regardless of the ordinary layout.
- Set `defaultTurn` to `AUTO` or `ARC`, and `startGear` to `SLOW`, `MEDIUM`, `HIGH` or `MAX`. The INIT selector is `hardware=X`. The same button can have a separate action after START.
- Use `A`, `B`, `X`, `Y`, `DPAD_UP`, `DPAD_DOWN`, `DPAD_LEFT`, `DPAD_RIGHT`, `LEFT_BUMPER`, `RIGHT_BUMPER`, `LEFT_TRIGGER`, `RIGHT_TRIGGER`, `LEFT_STICK` or `RIGHT_STICK`. For example, `CRAB=RIGHT_STICK` would move activation to R3 while keeping travel on the left stick and steering on the right.
- Keep each driving button unique. Use `NONE` to disable an optional binding and keep every key in the file. The stop button is required. Names are case-sensitive.
- Tune `CRAB_*`, gear fractions, precision and the trigger threshold in [DriveConstants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java). Follow the [calibration and PID tutorial](CALIBRATION.md) and [commissioning checklist](TODO.md).
