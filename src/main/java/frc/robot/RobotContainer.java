// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveSubsystem;

/**
 * Aquí se "arma" el robot: se crean los subsistemas, los controles y qué botón hace qué. En
 * command-based casi nada de lógica va en Robot.java; todo se declara aquí.
 */
public class RobotContainer {
  // Subsistemas
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();

  // Controles
  private final CommandXboxController m_driverController =
      new CommandXboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {
    configureBindings();

    // Comando por defecto del drivetrain: manejar con los sticks, relativo a la cancha.
    // Los signos negativos son porque en el Xbox "adelante" y "izquierda" dan valores negativos.
    m_robotDrive.setDefaultCommand(
        new RunCommand(
            () ->
                m_robotDrive.drive(
                    -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband),
                    true),
            m_robotDrive));
  }

  /** Qué hace cada botón. */
  private void configureBindings() {
    // Bumper derecho (mantener): ruedas en X para que no te empujen
    m_driverController.rightBumper().whileTrue(new RunCommand(m_robotDrive::setX, m_robotDrive));

    // X: reinicia el heading (el frente del robot pasa a ser "adelante")
    m_driverController.x().onTrue(new InstantCommand(m_robotDrive::zeroHeading, m_robotDrive));
  }

  /** Comando que corre en autónomo. */
  public Command getAutonomousCommand() {
    return Autos.none();
  }
}
