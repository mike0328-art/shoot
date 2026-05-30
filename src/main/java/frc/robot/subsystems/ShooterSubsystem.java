// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import javax.lang.model.util.Elements.Origin;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ShooterSubsystem extends SubsystemBase {
  /** Creates a new ShooterSubsystem. */
  private final SparkFlex LeftShooter;
  private final SparkFlex RightShooter;
  private final SparkFlexConfig LeftShooterConfig;
  private final SparkFlexConfig RightShooterConfig;
  private  final SimpleMotorFeedforward LeftShooterFeedforword;
  private  final SimpleMotorFeedforward RightShooterFeedforword;
  private double  LeftShooterFeedforwordOutput;
  private double RightShooterFeedforwordOutput;
  private double LeftShooterspeed;
  private double RightShooterspeed;

  private final TalonFX turningAngle;
  private final TalonFXConfiguration turningAngleConfig;
  private final CANcoder turningAngleCaNcoder;
  private final CANcoderConfiguration turningAngleCANcoderConfig;

  private final TalonFX indexer;
  private final TalonFXConfiguration indexerconfig;
  private final SimpleMotorFeedforward indexerFeedforward;
  private double indexerFeedforwardOutput;
  private double indexerspeed;

  private final MotionMagicVoltage motionmagicRequest;
  private final MotionMagicConfigs turningAngleMotionMagicConfigs;
  
  private double  turningAnglesetpoint;

  public ShooterSubsystem() {
  LeftShooter = new SparkFlex(Constants.Number.Leftshooter_ID,MotorType.kBrushless);
  RightShooter = new SparkFlex(Constants.Number.Rightshooter_ID,MotorType.kBrushless);
  LeftShooterConfig = new SparkFlexConfig();
  RightShooterConfig = new SparkFlexConfig();
  LeftShooterFeedforword = new SimpleMotorFeedforward(Constants.Number.LeftShooter_Ks, Constants.Number.LeftShooter_Kv);
  RightShooterFeedforword = new SimpleMotorFeedforward(Constants.Number.RightShooter_Ks, Constants.Number.RightShooter_Kv);

  LeftShooterConfig.idleMode(IdleMode.kCoast).inverted(true).smartCurrentLimit(Constants.Number.maxCurrent);
  RightShooterConfig.idleMode(IdleMode.kCoast).inverted(false).smartCurrentLimit(Constants.Number.maxCurrent);
  LeftShooter.configure(LeftShooterConfig, ResetMode.kResetSafeParameters ,PersistMode.kNoPersistParameters);
  RightShooter.configure(RightShooterConfig, ResetMode.kResetSafeParameters ,PersistMode.kNoPersistParameters);

  indexer = new TalonFX(Constants.Number.indexer_ID);
  indexerconfig = new TalonFXConfiguration();
  indexerFeedforward = new SimpleMotorFeedforward(Constants.Number.indexer_Ks, Constants.Number.indexer_Kv);

  indexerconfig.CurrentLimits.SupplyCurrentLimit = Constants.Number.maxCurrent;
  indexerconfig.CurrentLimits.SupplyCurrentLimitEnable = true;
  indexerconfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
  indexerconfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
  indexer.getConfigurator().apply(indexerconfig);

  turningAngle = new TalonFX(Constants.Number.turningAngle_ID);
  turningAngleConfig = new TalonFXConfiguration();
  turningAngleCaNcoder = new CANcoder(Constants.Number.turningAngleCANcoder_ID);
  turningAngleCANcoderConfig = new CANcoderConfiguration();
  
  turningAngleConfig.CurrentLimits.SupplyCurrentLimit = Constants.Number.maxCurrent;
  turningAngleConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
  turningAngleConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
  turningAngleConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
  turningAngleConfig.Slot1.GravityType = GravityTypeValue.Elevator_Static;
  turningAngleConfig.Slot1.kP = Constants.Number.turningAngle_kP;
  turningAngleConfig.Slot1.kI = Constants.Number.turningAngle_kI;
  turningAngleConfig.Slot1.kD = Constants.Number.turningAngle_kD;
  turningAngleConfig.Slot1.kS = Constants.Number.turningAngle_kS;
  turningAngleConfig.Slot1.kV = Constants.Number.turningAngle_kV; 
  turningAngleConfig.Slot1.kG = Constants.Number.turningAngle_kG;
  turningAngleConfig.Feedback.FeedbackRemoteSensorID = turningAngleCaNcoder.getDeviceID();
  turningAngleConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
  turningAngleConfig.Feedback.SensorToMechanismRatio = 1;
  turningAngle.getConfigurator().apply(turningAngleConfig);
  
  turningAngleMotionMagicConfigs = new MotionMagicConfigs();
  turningAngleMotionMagicConfigs.MotionMagicCruiseVelocity= Constants.Number.turningAngle_cruiseVelocity;
  turningAngleMotionMagicConfigs.MotionMagicAcceleration = Constants.Number.turningAngle_acceleration;
  turningAngleMotionMagicConfigs.MotionMagicJerk = Constants.Number.turningAngle_jerk;
  turningAngle.getConfigurator().apply(turningAngleMotionMagicConfigs);

 turningAngleCANcoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
 turningAngleCANcoderConfig.MagnetSensor.MagnetOffset = Constants.Number.MagnetOffset;
 turningAngleCaNcoder.getConfigurator().apply(turningAngleCANcoderConfig);

  zeroTurningAngle();

  motionmagicRequest = new MotionMagicVoltage(turningAnglesetpoint);
    // This method will be called once per scheduler run
  }

  public void setindexerspeed(double speed){
    indexerspeed = speed;
  }

  public void indexerStop(){
    indexerspeed = 0.0;
  }

  public boolean readtoshoot(){
  
    return Math.abs(getTurningAnglePosition() - turningAnglesetpoint) <= Constants.Number.turningAngleAcceptError;
  
  }
  public void setShooterspeed(double speed){
     LeftShooterspeed = speed;
     RightShooterspeed = speed;
  }
  public void shootStop(){
    LeftShooterspeed = 0;
    RightShooterspeed = 0;
  }
  public void zeroTurningAngle(){
    turningAngleCaNcoder.setPosition(0);
  }
  public void setTurningAnglefromConstants(){
    turningAnglesetpoint = Constants.Number.turningAnglesetpoint;
  }
  public void turningAnglesetpoint(double rotation){
    turningAnglesetpoint = rotation;
  }
  public double getTurningAnglePosition(){
    return turningAngleCaNcoder.getPosition().getValueAsDouble();
  }
  @Override
  public void periodic() {
      LeftShooterFeedforwordOutput = LeftShooterFeedforword.calculate(LeftShooterspeed/60);
      RightShooterFeedforwordOutput = RightShooterFeedforword.calculate(RightShooterspeed/60);
      indexerFeedforwardOutput = indexerFeedforward.calculate(indexerspeed/60);

      turningAngle.setControl(motionmagicRequest.withPosition(turningAnglesetpoint).withSlot(1));

      LeftShooter.setVoltage(LeftShooterFeedforwordOutput);
      RightShooter.setVoltage(RightShooterFeedforwordOutput);
      indexer.setVoltage(indexerFeedforwardOutput);
  }
}
