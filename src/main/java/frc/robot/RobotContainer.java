// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.EjeConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.EjeSubsystem;

/**
 * Aquí se "arma" el robot: se crean los subsistemas, los controles y qué botón hace qué. En
 * command-based casi nada de lógica va en Robot.java; todo se declara aquí.
 */
public class RobotContainer {
  // Subsistemas
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();
  private final EjeSubsystem m_eje51 =
      new EjeSubsystem(
          "CAN51", EjeConstants.kMotor51CanId, EjeConstants.kKpVelocidad51, EjeConstants.kKpPosicion51);
  private final EjeSubsystem m_eje52 =
      new EjeSubsystem(
          "CAN52", EjeConstants.kMotor52CanId, EjeConstants.kKpVelocidad52, EjeConstants.kKpPosicion52);

  // Control (todo el robot se maneja con un solo Xbox en el puerto 0)
  private final CommandXboxController m_driverController =
      new CommandXboxController(OIConstants.kDriverControllerPort);

  public RobotContainer() {
    configureDriveBindings();
    configureEjeBindings();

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

  /** Swerve: sticks (comando por defecto), RB y Start. */
  private void configureDriveBindings() {
    // Bumper derecho (mantener): ruedas en X para que no te empujen
    m_driverController.rightBumper().whileTrue(new RunCommand(m_robotDrive::setX, m_robotDrive));

    // Start: reinicia el heading (el frente del robot pasa a ser "adelante")
    m_driverController.start().onTrue(new InstantCommand(m_robotDrive::zeroHeading, m_robotDrive));
  }

  /**
   * Motores 52 (A/Y) y 51 (X/B). Mientras aprietas el botón gira; al soltarlo se queda retenido. Si
   * aprietas los dos botones de un mismo eje, se cancelan y se queda retenido.
   */
  private void configureEjeBindings() {
    var a = m_driverController.a();
    var b = m_driverController.b();
    var x = m_driverController.x();
    var y = m_driverController.y();

    // Motor 52: A hacia un lado, Y hacia el otro
    a.and(y.negate()).whileTrue(m_eje52.moverCommand(EjeConstants.kVelocidad52Rpm));
    y.and(a.negate()).whileTrue(m_eje52.moverCommand(-EjeConstants.kVelocidad52Rpm));

    // Motor 51: X hacia un lado, B hacia el otro
    x.and(b.negate()).whileTrue(m_eje51.moverCommand(EjeConstants.kVelocidad51Rpm));
    b.and(x.negate()).whileTrue(m_eje51.moverCommand(-EjeConstants.kVelocidad51Rpm));
  }

  /** Comando que corre en autónomo. */
  public Command getAutonomousCommand() {
    return Autos.none();
  }
}
