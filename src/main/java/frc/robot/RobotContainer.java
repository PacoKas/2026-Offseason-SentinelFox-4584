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

  // Controles
  private final CommandXboxController m_driverController =
      new CommandXboxController(OIConstants.kDriverControllerPort);
  private final CommandXboxController m_operatorController =
      new CommandXboxController(OIConstants.kOperatorControllerPort);

  public RobotContainer() {
    configureDriverBindings();
    configureOperatorBindings();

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

  /** Control 0 (Xbox): swerve. */
  private void configureDriverBindings() {
    // Bumper derecho (mantener): ruedas en X para que no te empujen
    m_driverController.rightBumper().whileTrue(new RunCommand(m_robotDrive::setX, m_robotDrive));

    // X: reinicia el heading (el frente del robot pasa a ser "adelante")
    m_driverController.x().onTrue(new InstantCommand(m_robotDrive::zeroHeading, m_robotDrive));
  }

  /**
   * Control 1 (Xbox): motores 51 (A/Y) y 52 (X/B). Mientras aprietas el botón gira; al soltarlo se
   * queda retenido. Si aprietas los dos botones de un mismo eje, se cancelan y se queda retenido.
   */
  private void configureOperatorBindings() {
    var a = m_operatorController.a();
    var b = m_operatorController.b();
    var x = m_operatorController.x();
    var y = m_operatorController.y();

    // Motor 51: A hacia un lado, Y hacia el otro
    a.and(y.negate()).whileTrue(m_eje51.moverCommand(EjeConstants.kVelocidad51Rpm));
    y.and(a.negate()).whileTrue(m_eje51.moverCommand(-EjeConstants.kVelocidad51Rpm));

    // Motor 52: X hacia un lado, B hacia el otro
    x.and(b.negate()).whileTrue(m_eje52.moverCommand(EjeConstants.kVelocidad52Rpm));
    b.and(x.negate()).whileTrue(m_eje52.moverCommand(-EjeConstants.kVelocidad52Rpm));
  }

  /** Comando que corre en autónomo. */
  public Command getAutonomousCommand() {
    return Autos.none();
  }
}
