// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.ADIS16470_IMU.IMUAxis;

/**
 * Constantes de todo el robot. Aquí solo van números y configuraciones fijas, nada de lógica.
 *
 * <p>Los valores del drivetrain vienen del robot de la temporada 2026 (REBUILT), donde ya
 * funcionaban en cancha.
 */
public final class Constants {
  public static final class DriveConstants {
    /** Velocidad física aproximada del swerve (sin limitador de driver). */
    public static final double kPhysicalMaxSpeedMetersPerSecond = 4.8;

    /** Limitador para que el driver no maneje al 100%. */
    public static final double kDriverSpeedLimit = 0.9;

    /** Velocidad máxima permitida = física * limitador. */
    public static final double kMaxSpeedMetersPerSecond =
        kPhysicalMaxSpeedMetersPerSecond * kDriverSpeedLimit;

    public static final double kMaxAngularSpeed = 2 * Math.PI; // radianes por segundo

    // Medidas del chasis
    /** Distancia entre el centro de las ruedas izquierdas y derechas. */
    public static final double kTrackWidth = Units.inchesToMeters(26);
    /** Distancia entre el centro de las ruedas de adelante y de atrás. */
    public static final double kWheelBase = Units.inchesToMeters(26);

    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2), // adelante izquierda
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2), // adelante derecha
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2), // atrás izquierda
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2)); // atrás derecha

    // Offset de cada módulo respecto al chasis, en radianes
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // IDs de CAN de los SPARK MAX
    public static final int kFrontLeftDrivingCanId = 11;
    public static final int kRearLeftDrivingCanId = 31;
    public static final int kFrontRightDrivingCanId = 21;
    public static final int kRearRightDrivingCanId = 41;

    public static final int kFrontLeftTurningCanId = 12;
    public static final int kRearLeftTurningCanId = 32;
    public static final int kFrontRightTurningCanId = 22;
    public static final int kRearRightTurningCanId = 42;

    // Gyro (ADIS16470)
    public static final boolean kGyroReversed = false;
    /** Si el heading nunca cambia, el gyro puede estar montado con el yaw en X o Y. */
    public static final IMUAxis kGyroYawAxis = IMUAxis.kZ;
    /** Algunas configuraciones del IMU reportan vueltas en lugar de grados. */
    public static final boolean kGyroAngleIsRotations = false;
    /** Offset de montaje del gyro, en grados. */
    public static final double kGyroMountingOffsetDeg = 0.0;
  }

  public static final class ModuleConstants {
    // El MAXSwerve puede llevar piñón de 12T, 13T o 14T. Más dientes = más rápido.
    public static final int kDrivingMotorPinionTeeth = 14;

    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 dientes en el bevel de la rueda, 22 en el spur de la primera etapa, 15 en el piñón bevel
    public static final double kDrivingMotorReduction =
        (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps =
        (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters) / kDrivingMotorReduction;
  }

  public static final class OIConstants {
    /** Control 0: Xbox del driver (swerve). */
    public static final int kDriverControllerPort = 0;
    /** Control 1: Xbox del operador (motores 51 y 52). */
    public static final int kOperatorControllerPort = 1;
    public static final double kDriveDeadband = 0.05;
  }

  /** Ejes de los SPARK MAX 51 y 52. Valores iniciales de prueba: ajustar con el mecanismo real. */
  public static final class EjeConstants {
    public static final int kMotor51CanId = 51;
    public static final int kMotor52CanId = 52;

    // RPM de la flecha del motor, sin aplicar reducción.
    public static final double kVelocidad51Rpm = 100.0;
    public static final double kVelocidad52Rpm = 100.0;

    public static final double kKpVelocidad51 = 0.0002;
    public static final double kKpVelocidad52 = 0.0002;
    public static final double kKvVelocidad = 0.0021; // Voltios por RPM; ajustar.
    public static final double kKpPosicion51 = 0.005;
    public static final double kKpPosicion52 = 0.005;

    /** Salida máxima del motor (0.15 = 15%). */
    public static final double kSalidaMaxima = 0.15;
    public static final int kLimiteCorrienteA = 20;
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }
}
