## Changes Needed

### Velocity to Power - LauncherSubsystem - INTAKE AND TRANSFER

1. Change motors to RUN_WITHOUT_ENCODERS instead of RUN_USING_ENCODERS
2. Change setVelocity to setPower - name change - check stopAll as well
3. Change method names from velocity to power -> REFACTOR to update all instances. 
4. Change intake, transfer, and outtake in Constants. Talk to build team about speeds. Power is -1.0-1.0 
5. Check telemetry - Can still read velocity if encoder is plugged in

### Stop wiggling in auto
1. Can increase P to increase speed.
2. Decrease P to fix wiggles when driving
3. Decrease D if wiggling in place 
4. If it is only when parking, increase D.

### Turret AutoAim
1. import TurretSubsystem in teleop
2. Choose: have it aim all the time (comment out bumper code) or when bumper is pressed
3. Add call in aimAtAngle from turret subsystem - replace code in bumper pressed or outside the commented out code
4. increase turretAimKP if lagging; decrease of overshooting or oscillates 
5. To tune location - Aim bot. Adjust coordinates until the hood is aimed correctly.
6. May want to change serve range degrees in Turretsubsystem


## Considerations
1. Clean auto code - I think some might be from first meet
2. Add second motor to launcher
3. define set positions for auto
4. add camera to tell if tip has occurred 


### Auto
1. Try driveNear for midpoints - should speed up pathing, but not sure on repeatability



## Changes Made
1. Added panels graphing for intake current in teleop
2. Reorganized and renamed constants to make them easier to find in panels

