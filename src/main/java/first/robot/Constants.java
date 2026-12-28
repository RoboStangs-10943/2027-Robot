// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.math.util.Units;
//import swervelib.math.Matter;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean constants. This
 * class should not be used for any other purpose. All constants should be declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants
{

  // CAREFUL: only WHEEL_LOCK_TIME is used anywhere right now, and even that one has no effect (see Robot.java). The rest
  // came with the YAGSL example project we started from. Changing them does NOT change the robot. The real numbers are in:
  //  - top speed and stick deadband:  driveStream in RobotContainer.java
  //  - gear ratios, wheel size, IDs:  src/main/deploy/swerve/base/
  //  - weight, for autos:             src/main/deploy/pathplanner/settings.json

  // Not used. 148 lb minus 20.3 lb, turned into kilograms (0.453592 kg in a pound). That's about 57.9 kg.
  public static final double ROBOT_MASS = (148 - 20.3) * 0.453592;
//  public static final Matter CHASSIS    = new Matter(new Translation3d(0, 0, Units.inchesToMeters(8)), ROBOT_MASS);
  // Not used. The "sprk max" is a REV motor controller, and our swerve uses Kraken motors instead.
  public static final double LOOP_TIME  = 0.13; //s, 20ms + 110ms sprk max velocity lag
  // Not used. 14.5 feet per second is about 4.4 meters per second.
  public static final double MAX_SPEED  = Units.feetToMeters(14.5);

//  public static final class AutonConstants
//  {
//
//    public static final PIDConstants TRANSLATION_PID = new PIDConstants(0.7, 0, 0);
//    public static final PIDConstants ANGLE_PID       = new PIDConstants(0.4, 0, 0.01);
//  }

  public static final class DrivebaseConstants
  {

    // Meant to be how long the motors keep braking after the robot is disabled. Robot.java times it, but nothing happens
    // when the time is up, so changing this number does nothing yet.
    public static final double WHEEL_LOCK_TIME = 10; // seconds
  }

  public static class OperatorConstants
  {

    // Joystick Deadband: how far a stick has to move before it counts, so a stick that doesn't sit exactly in the
    // middle can't make the robot creep. Not used: the real one is withDeadband(0.05) in RobotContainer.java.
    public static final double DEADBAND        = 0.1;
    public static final double LEFT_Y_DEADBAND = 0.1;
    public static final double RIGHT_X_DEADBAND = 0.1;
    public static final double TURN_CONSTANT    = 6;
  }
}
