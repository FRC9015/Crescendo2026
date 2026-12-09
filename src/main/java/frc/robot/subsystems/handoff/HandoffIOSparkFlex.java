package frc.robot.subsystems.handoff;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOInputs;

public class HandoffIOSparkFlex implements HandoffIO{
private final SparkFlex motor;
private final RelativeEncoder encoder; 
private final SparkClosedLoopController controller;
private boolean configured;
private double targetRPM = 0.0;

public HandoffIOSparkFlex (int motorID) {
    motor = new Sparkflex(motorID, MotorType.kBrushless);
    encoder = motor.getEncoder();
    controller = motor.getClosedLoopController();

    configured = configureMotor (motor, ShooterConstants.TOP_INVERTED)
}
private boolean configureMotor (Sparkflex motor, boolean inverted){
    SparkFlexConfig config = new SparkFlexConfig()
    config
    .inverted(inverted)
    .idleMode(IdleMode.kCoast)
    .smartCurrentLimit(HandoffConstants.CURRENT_LIMIT_AMPS)
    .voltageCompensation(HandoffConstants.NOMINAL_VOLTAGE);

    config.encoder.positionConversionFactor (factor:1.0).velocityConversionFactor(factor:1.0);
    config 
    .closedLoop
    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
    .pid (ShooterConstants.KP,ShooterConstants.KI, ShooterConstants.KD)
    .outputRange(
        -ShooterConstants.MAX_OUTPUT_VOLTS / ShooterConstants.NOMINAL_VOLTAGE;
        ShooterConstants.MAX_OUTPUT_VOLTS /ShooterConstants.NOMINAL_VOLTAGE);

config.encoder.positionConversionFactor(factor:1.0).velocityConversionFactor (factor: 1.0);
config 
.signals 
.primaryEncoderPositionAlwaysOn(enabled:true)
.primaryEncoderVelocityPeriodMs (ShooterConstants.STATUS_PERIOD_MS)
.appliedOutputPeriodMs (ShooterConstants.STATUS_PERIOD_MS)
.busVoltagePeriodMs(ShooterConstants.STATUS_PERIOD_MS)
.outputCurrentPeriodMs (ShooterConstants.STATUS_PERIOD_MS)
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
public void updateInputs (ShooterIOInputs inputs) {
    inputs.appliedVolts = motor.getAppliedOutput () * motor.getBusVoltage();
    inputs.currentAmps = motor.getOutputCurrent();
    inputs.velocityRPM = encoder.getVelocity();
    inputs.targetRPM = targetRPM; 
    inputs.configured = configured;
    inputs.configured = true
    inputs.flywheelAtSpeed = 
    configured
    && configured
    && targetRPM != 0.0 
    && Math.abs

}
}
