package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.EjeConstants;

/**
 * Un eje movido por un NEO con SPARK MAX.
 *
 * <p>Mientras se aprieta un botón gira a velocidad fija (lazo cerrado de velocidad, slot 0). Al
 * soltarlo guarda la posición una sola vez y la retiene (lazo cerrado de posición, slot 1).
 *
 * <p>Es una clase que se usa dos veces (motor 51 y motor 52), igual que MAXSwerveModule se usa
 * cuatro veces en el drivetrain.
 */
public class EjeSubsystem extends SubsystemBase {
  private final String m_nombre;
  private final SparkMax m_motor;
  private final RelativeEncoder m_encoder;
  private final SparkClosedLoopController m_pid;
  private final boolean m_configurado;

  private double m_posicionRetenida;
  private double m_velocidadObjetivo;

  /**
   * @param nombre nombre para el dashboard, por ejemplo "CAN51"
   * @param canId ID de CAN del SPARK MAX
   * @param kpVelocidad P del lazo de velocidad
   * @param kpPosicion P del lazo de posición
   */
  public EjeSubsystem(String nombre, int canId, double kpVelocidad, double kpPosicion) {
    m_nombre = nombre;
    m_motor = new SparkMax(canId, MotorType.kBrushless);
    m_encoder = m_motor.getEncoder();
    m_pid = m_motor.getClosedLoopController();

    m_configurado = configurar(kpVelocidad, kpPosicion);
    if (!m_configurado) {
      DriverStation.reportError("Error configurando SPARK MAX " + canId + "; revisar CAN.", false);
    }

    m_posicionRetenida = m_encoder.getPosition();

    // Si nadie está moviendo el eje, se queda retenido en su posición.
    setDefaultCommand(retenerCommand());
  }

  private boolean configurar(double kpVelocidad, double kpPosicion) {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(EjeConstants.kLimiteCorrienteA)
        .inverted(false);

    // Una vuelta del MOTOR = 360 grados. No se aplica ninguna reducción.
    config.encoder
        .positionConversionFactor(360.0)
        .velocityConversionFactor(1.0); // La velocidad sigue en RPM del motor.
    config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(kpVelocidad, 0.0, 0.0, ClosedLoopSlot.kSlot0)
        .outputRange(-EjeConstants.kSalidaMaxima, EjeConstants.kSalidaMaxima, ClosedLoopSlot.kSlot0)
        .pid(kpPosicion, 0.0, 0.0, ClosedLoopSlot.kSlot1)
        .outputRange(-EjeConstants.kSalidaMaxima, EjeConstants.kSalidaMaxima, ClosedLoopSlot.kSlot1)
        .positionWrappingEnabled(false);
    config.closedLoop.feedForward.kV(EjeConstants.kKvVelocidad, ClosedLoopSlot.kSlot0);

    return m_motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
        == REVLibError.kOk;
  }

  /** Gira a la velocidad dada (RPM del motor). */
  private void girar(double velocidadRpm) {
    m_velocidadObjetivo = velocidadRpm;
    if (!m_configurado) {
      m_motor.stopMotor();
      return;
    }
    m_pid.setSetpoint(velocidadRpm, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  /** Guarda la posición actual como la posición a retener. */
  private void capturarPosicion() {
    m_posicionRetenida = m_encoder.getPosition();
    m_velocidadObjetivo = 0.0;
  }

  /** Mantiene el eje en la posición retenida. */
  private void retener() {
    if (!m_configurado) {
      m_motor.stopMotor();
      return;
    }
    m_pid.setSetpoint(m_posicionRetenida, ControlType.kPosition, ClosedLoopSlot.kSlot1);
  }

  /** Comando: gira mientras esté activo (por ejemplo, mientras se aprieta un botón). */
  public Command moverCommand(double velocidadRpm) {
    return runEnd(() -> girar(velocidadRpm), this::capturarPosicion).withName(m_nombre + " mover");
  }

  /**
   * Comando: retiene la posición. Al empezar captura la posición actual, así al habilitar el robot
   * se queda donde está y no intenta regresar a cero.
   */
  public Command retenerCommand() {
    return startRun(this::capturarPosicion, this::retener).withName(m_nombre + " retener");
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(m_nombre + "/Posicion motor grados", m_encoder.getPosition());
    SmartDashboard.putNumber(m_nombre + "/Posicion retenida grados", m_posicionRetenida);
    SmartDashboard.putNumber(m_nombre + "/Velocidad motor RPM", m_encoder.getVelocity());
    SmartDashboard.putNumber(m_nombre + "/Velocidad objetivo RPM", m_velocidadObjetivo);
    SmartDashboard.putBoolean(m_nombre + "/Configurado", m_configurado);
  }
}
