// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Constants.IntakeConstants;
import frc.robot.commands.ShootCommand;
import frc.robot.subsystems.ClimbSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;

public class RobotContainer {
  public final CommandPS5Controller driver = new CommandPS5Controller(0);

  private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  private final TransferSubsystem transferSubsystem = new TransferSubsystem();
  private final ShooterSubsystem shooterSubsystem = new ShooterSubsystem();
  private final ClimbSubsystem climbSubsystem = new ClimbSubsystem();

  private final ShootCommand shootCommand = new ShootCommand(shooterSubsystem, transferSubsystem, intakeSubsystem);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    driver.cross().onTrue(
      new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos))
    );

    driver.triangle().onTrue(
      new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kStowedPos))
    );

    driver.circle().whileTrue(
      new InstantCommand(() -> intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed))
    );

    driver.circle().whileFalse(
      new InstantCommand(() -> intakeSubsystem.runIntake(0))
    );

    driver.R1().whileTrue(shootCommand);
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}