package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
  private final ShooterIO io;

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  /** Sets independent top and bottom motor velocities in RPM. */
  public void setShooterSpeed(double topRPM, double bottomRPM) {
    io.setFlyWheelSpeed(topRPM, bottomRPM);
  }

  public Command runShooterAtSpeed(double topRPM, double bottomRPM) {
    return this.startEnd(() -> setShooterSpeed(topRPM, bottomRPM), this::stopShooter);
  }

  public void stopShooter() {
    io.stopFlywheels();
  }

  public Command stopFlywheels() {
    return this.runOnce(this::stopShooter);
  }

  public boolean returnShooterAtSetpoint() {
    return inputs.flywheelAtSpeed;
  }

  @Override
  public void periodic() {
    if (DriverStation.isDisabled()) {
      stopShooter();
    }
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);
  }
}
