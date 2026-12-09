package frc.robot.subsystems.handoff;

import org.littletonrobotics.junction.AutoLog;

public interface HandoffIO {
    @AutoLog
public class HandoffIO {
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double velocityRPM = 0.0;
    public double targetRPM = 0.0;
    public boolean configured = false;
    public boolean flywheelAtSpeed = false;
}

default void updateInputs (HandoffIOInputs inputs) {}

default void setFlyWheelSpeed (RPM) {}

default void stopFlywheels () {}

default void setBrakeMode (boolean enable) {}
}
