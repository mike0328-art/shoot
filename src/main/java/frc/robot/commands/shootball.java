// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.ctre.phoenix.motorcontrol.IFollower;
import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ShooterSubsystem;

public class shootball extends Command {
  /** Creates a new shootball. */
  private final ShooterSubsystem m_shooterSubsystem;
  private final BooleanSupplier ifShootfunc;

  private boolean ifShoot = false;
  public shootball(ShooterSubsystem shooterSubsystem, BooleanSupplier ifShootfunc) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.m_shooterSubsystem = shooterSubsystem;
    this.ifShootfunc = ifShootfunc;
    addRequirements(m_shooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
  ifShoot = ifShootfunc.getAsBoolean();

  if (ifShoot && m_shooterSubsystem.readtoshoot()) {
    m_shooterSubsystem.Shooterspeed();
  }
    else {
      m_shooterSubsystem.shootStop();
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_shooterSubsystem.shootStop();
  
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
