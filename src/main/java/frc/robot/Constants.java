// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.Unit;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
   
  }
  public class Number {
  public static final int Leftshooter_ID = 1;
  public static final int Rightshooter_ID = 2;
  public static final int turningAngle_ID = 3;
  public static final int turningAngleCANcoder_ID = 4;
  public static final int indexer_ID = 5;

  public static final double LeftShooter_Ks = 0;
  public static final double LeftShooter_Kv = 0;
  public static final double RightShooter_Kv = 0;
  public static final double RightShooter_Ks = 0;
  public static final int maxCurrent = 80;

  public static final double turningAngle_kP = 0.1;
  public static final double turningAngle_kI = 0;
  public static final double turningAngle_kD = 0;
  public static final double turningAngle_kS = 0;
  public static final double turningAngle_kV = 0;
  public static final double turningAngle_kG = 0;
  public static  double turningAngle_cruiseVelocity = 0;
  public static  double turningAngle_acceleration = 0;
  public static  double turningAngle_jerk = 0;
  public static final double MagnetOffset = 0;
  public static final double turningAnglesetpoint = 0;
  public static final double turningAngleAcceptError = 0.5;
  public static final double indexer_Ks = 0;
  public static final double indexer_Kv = 0;
   
}}
