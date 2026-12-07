package frc.robot.subsystems.shooter;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOSparkFlex implements ShooterIO {
  private final SparkFlex topMotor;
  private final SparkFlex bottomMotor;
  private final RelativeEncoder topEncoder;
  private final RelativeEncoder bottomEncoder;
  private final SparkClosedLoopController topController;
  private final SparkClosedLoopController bottomController;
  private boolean topConfigured;
  private boolean bottomConfigured;
  private double topTargetRPM = 0.0;
  private double bottomTargetRPM = 0.0;

  public ShooterIOSparkFlex(int motorIDTop, int motorIDBootm) {
    topMotor = new SparkFlex(motorIDTop, MotorType.kBrushless);
    bottomMotor = new SparkFlex(motorIDBootm, MotorType.kBrushless);
    topEncoder = topMotor.getEncoder();
    bottomEncoder = bottomMotor.getEncoder();
    topController = topMotor.getClosedLoopController();
    bottomController = bottomMotor.getClosedLoopController();

    topConfigured = configureMotor(topMotor, ShooterConstants.TOP_INVERTED);
    bottomConfigured = true; // configureMotor(bottomMotor, ShooterConstants.BOTTOM_INVERTED);
  }

  private boolean configureMotor(SparkFlex motor, boolean inverted) {
    SparkFlexConfig config = new SparkFlexConfig();
    config
        .inverted(inverted)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(ShooterConstants.CURRENT_LIMIT_AMPS)
        .voltageCompensation(ShooterConstants.NOMINAL_VOLTAGE);
    // Integrated encoder velocity remains in motor RPM.
    config.encoder.positionConversionFactor(1.0).velocityConversionFactor(1.0);
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(ShooterConstants.KP, ShooterConstants.KI, ShooterConstants.KD)
        .outputRange(
            -ShooterConstants.MAX_OUTPUT_VOLTS / ShooterConstants.NOMINAL_VOLTAGE,
            ShooterConstants.MAX_OUTPUT_VOLTS / ShooterConstants.NOMINAL_VOLTAGE);
    config.closedLoop.feedForward.kS(ShooterConstants.KS).kV(ShooterConstants.KV);
    config
        .signals
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(ShooterConstants.STATUS_PERIOD_MS)
        .appliedOutputPeriodMs(ShooterConstants.STATUS_PERIOD_MS)
        .busVoltagePeriodMs(ShooterConstants.STATUS_PERIOD_MS)
        .outputCurrentPeriodMs(ShooterConstants.STATUS_PERIOD_MS)
        .motorTemperaturePeriodMs(ShooterConstants.TEMPERATURE_PERIOD_MS);

    for (int attempt = 0; attempt < ShooterConstants.CONFIG_RETRIES; attempt++) {
      if (motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
          == REVLibError.kOk) {
        return true;
      }
    }
    return false;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.topAppliedVolts = topMotor.getAppliedOutput() * topMotor.getBusVoltage();
    inputs.bottomAppliedVolts = bottomMotor.getAppliedOutput() * bottomMotor.getBusVoltage();
    inputs.topCurrentAmps = topMotor.getOutputCurrent();
    inputs.bottomCurrentAmps = bottomMotor.getOutputCurrent();
    inputs.topVelocityRPM = topEncoder.getVelocity();
    inputs.bottomVelocityRPM = bottomEncoder.getVelocity();
    inputs.topTargetRPM = topTargetRPM;
    inputs.bottomTargetRPM = bottomTargetRPM;
    inputs.topConfigured = topConfigured;
    inputs.bottomConfigured = true;
    inputs.flywheelAtSpeed =
        topConfigured
            && bottomConfigured
            && topTargetRPM != 0.0
            && bottomTargetRPM != 0.0
            && Math.abs(inputs.topVelocityRPM - topTargetRPM)
                <= ShooterConstants.FLYWHEEL_RPM_TOLERANCE
            && Math.abs(inputs.bottomVelocityRPM - bottomTargetRPM)
                <= ShooterConstants.FLYWHEEL_RPM_TOLERANCE;
  }

  @Override
  public void setFlyWheelSpeed(double topRPM, double bottomRPM) {
    if (!topConfigured
        || !bottomConfigured
        || !Double.isFinite(topRPM)
        || !Double.isFinite(bottomRPM)) {
      stopFlywheels();
      return;
    }
    topTargetRPM = MathUtil.clamp(topRPM, -ShooterConstants.MAX_RPM, ShooterConstants.MAX_RPM);
    bottomTargetRPM =
        MathUtil.clamp(bottomRPM, -ShooterConstants.MAX_RPM, ShooterConstants.MAX_RPM);
    if (topTargetRPM == 0.0) {
      topMotor.stopMotor();
    } else {
      topController.setSetpoint(topTargetRPM, ControlType.kVelocity);
    }
    if (bottomTargetRPM == 0.0) {
      bottomMotor.stopMotor();
    } else {
      bottomController.setSetpoint(bottomTargetRPM, ControlType.kVelocity);
    }
  }

  @Override
  public void stopFlywheels() {
    topTargetRPM = 0.0;
    bottomTargetRPM = 0.0;
    topMotor.stopMotor();
    bottomMotor.stopMotor();
  }

  @Override
  public void setBrakeMode(boolean enable) {
    SparkFlexConfig config = new SparkFlexConfig();
    config.idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast);
    // Preserve the rest of the configuration and avoid writing flash at runtime.
    topConfigured &=
        topMotor.configure(
                config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)
            == REVLibError.kOk;
    bottomConfigured &=
        bottomMotor.configure(
                config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)
            == REVLibError.kOk;
    if (!topConfigured || !bottomConfigured) {
      stopFlywheels();
    }
  }
}
