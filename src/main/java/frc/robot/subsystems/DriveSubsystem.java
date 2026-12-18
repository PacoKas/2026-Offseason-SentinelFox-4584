package frc.robot.subsystems;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

/**
 * Drivetrain swerve MAXSwerve (4 módulos NEO + SPARK MAX, gyro ADIS16470).
 *
 * <p>Viene del robot 2026 (REBUILT), sin la parte de auto-aim con cámara. La lógica de manejo,
 * odometría y gyro es la misma que ya funcionaba.
 */
public class DriveSubsystem extends SubsystemBase {
  private final MAXSwerveModule m_frontLeft =
      new MAXSwerveModule(
          DriveConstants.kFrontLeftDrivingCanId,
          DriveConstants.kFrontLeftTurningCanId,
          DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight =
      new MAXSwerveModule(
          DriveConstants.kFrontRightDrivingCanId,
          DriveConstants.kFrontRightTurningCanId,
          DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft =
      new MAXSwerveModule(
          DriveConstants.kRearLeftDrivingCanId,
          DriveConstants.kRearLeftTurningCanId,
          DriveConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight =
      new MAXSwerveModule(
          DriveConstants.kRearRightDrivingCanId,
          DriveConstants.kRearRightTurningCanId,
          DriveConstants.kBackRightChassisAngularOffset);

  private final ADIS16470_IMU m_gyro = new ADIS16470_IMU();

  /** Odometría: calcula dónde está el robot en la cancha con los encoders y el gyro. */
  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(DriveConstants.kDriveKinematics, getGyroRotation(), getModulePositions());

  /** Últimas velocidades que se le mandaron al chasis (las usará PathPlanner). */
  private ChassisSpeeds m_lastChassisSpeeds = new ChassisSpeeds();

  public DriveSubsystem() {
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
    m_gyro.calibrate();
    m_gyro.reset();
  }

  @Override
  public void periodic() {
    m_odometry.update(getGyroRotation(), getModulePositions());

    Pose2d pose = getPose();
    SmartDashboard.putNumber("Drive/HeadingDeg", getHeading());
    SmartDashboard.putNumber("Drive/TurnRateDps", getTurnRate());
    SmartDashboard.putNumber("Drive/PoseX", pose.getX());
    SmartDashboard.putNumber("Drive/PoseY", pose.getY());
    SmartDashboard.putNumber("Drive/PoseDeg", pose.getRotation().getDegrees());
  }

  /** Posición estimada del robot en la cancha. */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /** Reinicia la odometría a una posición dada. */
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(getGyroRotation(), getModulePositions(), pose);
  }

  /**
   * Maneja el robot con valores del joystick.
   *
   * @param xSpeed velocidad hacia adelante, de -1 a 1
   * @param ySpeed velocidad hacia los lados (izquierda positiva), de -1 a 1
   * @param rot velocidad de giro (antihorario positivo), de -1 a 1
   * @param fieldRelative true para manejar relativo a la cancha, false relativo al robot
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    double xSpeedDelivered = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;

    ChassisSpeeds speeds =
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeedDelivered, ySpeedDelivered, rotDelivered, getGyroRotation())
            : new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered);

    m_lastChassisSpeeds = speeds;
    SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, DriveConstants.kMaxSpeedMetersPerSecond);

    // false: si el joystick está quieto, las ruedas se quedan en su último ángulo
    // en lugar de regresar a 0 (igual que en el robot 2026).
    m_frontLeft.setDesiredState(states[0], false);
    m_frontRight.setDesiredState(states[1], false);
    m_rearLeft.setDesiredState(states[2], false);
    m_rearRight.setDesiredState(states[3], false);
  }

  /**
   * Velocidades robot-relative reales, medidas con los encoders de los módulos. PathPlanner las
   * usará como feedback (antes se regresaba lo que se mandó, no lo que el robot hacía de verdad).
   */
  public ChassisSpeeds getRobotRelativeSpeeds() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
  }

  /** Lo último que se le mandó al chasis. */
  public ChassisSpeeds getCommandedSpeeds() {
    return m_lastChassisSpeeds;
  }

  private SwerveModuleState[] getModuleStates() {
    return new SwerveModuleState[] {
      m_frontLeft.getState(), m_frontRight.getState(), m_rearLeft.getState(), m_rearRight.getState()
    };
  }

  /** Maneja con velocidades robot-relative en m/s y rad/s. Lo usa PathPlanner. */
  public void driveRobotRelative(ChassisSpeeds speeds) {
    m_lastChassisSpeeds = speeds;
    setModuleStates(DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds));
  }

  /** Pone las ruedas en X para que no empujen al robot. */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Pone el heading del robot en 0 (hacia donde esté viendo ahorita). */
  public void zeroHeading() {
    m_gyro.reset();
  }

  /** Heading del robot en grados. */
  public double getHeading() {
    return getGyroRotation().getDegrees();
  }

  /** Velocidad de giro del robot en grados por segundo. */
  public double getTurnRate() {
    return m_gyro.getRate(DriveConstants.kGyroYawAxis) * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      m_frontLeft.getPosition(),
      m_frontRight.getPosition(),
      m_rearLeft.getPosition(),
      m_rearRight.getPosition()
    };
  }

  private Rotation2d getGyroRotation() {
    double angle = m_gyro.getAngle(DriveConstants.kGyroYawAxis);
    if (DriveConstants.kGyroAngleIsRotations) {
      angle = Units.rotationsToDegrees(angle);
    }
    double adjusted =
        (DriveConstants.kGyroReversed ? -angle : angle) + DriveConstants.kGyroMountingOffsetDeg;
    return Rotation2d.fromDegrees(adjusted);
  }
}
