# TeleOpOnePlayer

Select **TeleOpOnePlayer** on the Driver Station and assign one controller to Gamepad 1.

## Before PLAY

After **Backwards ParkB** or **Backwards ParkR**, check the displayed alliance and pose. The robot uses the last position measured during autonomous.

For standalone practice, place the robot at the corresponding Backwards Park starting position and heading. During INIT, press **D-pad Left** for Red or **D-pad Right** for Blue. Without a selection or a saved pose, the robot assumes (0, 0, 0) and targets the hive on its estimated half of the field. A wrong starting pose will throw off turret aim.

**PLAY starts both turrets tracking.** Both gates start closed, and the intake, transfer and flywheels start off. The pushback ramp starts up and returns up on STOP.

## Gamepad 1

| PlayStation | Xbox | Action |
| --- | --- | --- |
| Left stick | Left stick | Drive and strafe relative to the field |
| Right stick horizontal | Right stick horizontal | Turn |
| Hold L2 | Hold LT | Drive and turn at 35% speed |
| Options | Start | Reset the drive reference while facing your driver station |
| Hold D-pad Left | Hold D-pad Left | Turn the chassis toward a visible Limelight tag. Release for manual turning |
| R3 | Right stick click | Toggle tracking on both turrets |
| L3 | Left stick click | Cycle the target cell through Auto, Audience and Far |
| D-pad Down | D-pad Down | Toggle the selected flywheels |
| Share | Back | Cycle through both wheels, nectar only and pollen only |
| L1 | LB | Toggle the nectar gate |
| R1 | RB | Toggle the pollen gate |
| Hold R2 | Hold RT | Open both gates. Release to restore the individual settings |
| Square | X | Toggle intake |
| D-pad Right | D-pad Right | Toggle transfer |
| Hold Triangle | Hold Y | Reverse intake and transfer |
| Circle | B | Reverse for 100 ms with half intake power and full transfer power |
| Cross | A | Toggle the pushback ramp down or up |

Auto selects the cell on the robot's side of midfield. Heading reset only changes the driving reference. The turrets continue to use field odometry.

Flywheel selection changes take effect immediately when enabled. The targets are 3,525 RPM for nectar and 2,700 RPM for pollen. Check the actual RPM and turret status before feeding. Gates operate independently of flywheel speed and aim.

Red LEDs mean closed. Blue means the nectar gate is open and yellow means the pollen gate is open. Release R2 / RT before changing individual gate settings. Reverse temporarily overrides intake and transfer, then restores their previous settings.
