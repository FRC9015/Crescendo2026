package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public double topAppliedVolts = 0.0;
    public double bottomAppliedVolts = 0.0;
    public double topCurrentAmps = 0.0;
    public double bottomCurrentAmps = 0.0;
    public double topVelocityRPM = 0.0;
    public double bottomVelocityRPM = 0.0;
    public double topTargetRPM = 0.0;
    public double bottomTargetRPM = 0.0;
    public boolean topConfigured = false;
    public boolean bottomConfigured = false;
    public boolean flywheelAtSpeed = false;
  }

  default void updateInputs(ShooterIOInputs inputs) {}

  /** Sets independent top and bottom motor velocities in RPM. */
  default void setFlyWheelSpeed(double topRPM, double bottomRPM) {}

  default void stopFlywheels() {}

  default void setBrakeMode(boolean enable) {}
}
