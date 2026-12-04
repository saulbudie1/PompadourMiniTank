<p align="center">
  <img src="preview_pics/default.png" alt="" width="200">
</p>

# Pompadour Mini Tank - Firmware code PID fitted for Team 1's Calibur Robotics machine.

Firmware for the DarkNUS Standard robot. The code is in `darkstd/` (STM32F407 Dev Board C, STM32CubeIDE).

The PID values for each chassis motors, yaw and pitch with additional behaviors built on top to custom fit Team 1 robot for Calibur Robotics DarkNUS Program AY26/27.

Team members: Thai Thanh, Zhong Chen, Ken, Nate, Soham, Jarell.

## Credits

This is an adaptation of Team 3's code. Thank you to Calibur Robotics seniors and everyone on Team 3 and, and especially to **Mark and Tanush** for the updated code.

- Code adaptation, migration and completion: [Zhong Chen](https://github.com/Potatodef)
- PID tunings and additional behaviors: [Thai Thanh](https://github.com/saulbudie1)

## What was changed for this robot

- PID values for the four chassis wheels, gimbal yaw, gimbal pitch and the feeder.
- Spin: higher spin speed cap, and the side dial spins in every left-switch position, so the robot can shoot while it spins.
- Gyro drift correction: the gyro bias is learned whenever the robot is still, so the gimbal yaw does not creep.
- Feeder unjam: if the feeder is told to fire but stops turning, it backs up slowly for a moment, then feeds normally again.

The values are in `darkstd/Core/robot_config/darknus_2026_config.h` and `darknus_2026_spin.h`.

## Remote (DR16)

| Position | Left switch | Right switch |
|:---:|---|---|
| **UP** | Fire | Everything off |
| **MIDDLE** | Flywheels on | Gimbal only |
| **DOWN** | Launcher off | Gimbal and chassis |

**Side dial:** turn it to spin the chassis. It works in every left-switch position, so left switch UP plus the dial shoots while spinning. After switching on, bring the dial to centre once before it will spin.

## Build and flash

1. Open `darkstd/` in STM32CubeIDE and build the Debug configuration.
2. Put the right switch UP, then flash over ST-Link.
3. Keep the robot still for about 5 seconds after power-on while the gyro calibrates.

## What is in this repo

- `darkstd/`: the firmware project.
- `tests/`: host tests for the logic code. Run `make -C tests test`.
- `tools/bench3/`: bench GUI for tuning and testing.
- `docs/`: design notes.

## Resources

- [Motor Conversion setup (DarkSTD resources, team SharePoint, Special Thanks to Mark and Team 3)](https://nusu.sharepoint.com/sites/NUSRoboMasterDarkNUSTeam/Shared%20Documents/Forms/AllItems.aspx?id=%2Fsites%2FNUSRoboMasterDarkNUSTeam%2FShared%20Documents%2FGeneral%2FDarkSTD%20resources%2FFirmware%2FMotor%20Conversion%20setup&viewid=698988b5-2668-4f8d-b2b7-42f6233f94e3&ga=1)
