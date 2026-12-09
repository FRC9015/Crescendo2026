package frc.robot.subsystems.handoff;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOInputs;

public class Handoff extends SubsystemBase {
    private final HandoffIOInputsAutoLogged inputs = new HandoffIOInputsAutoLogged ();
    private final ShooterIO io; 

    public Handoff (HandoffIO io) {
        this.io = io;
    }


    public void setHandoffSpeed (double RPM) {
        io.setFlyWheelSpeed (RPM);
    }

    public Command runHandoffAtSpeed (double RPM){
        return this.startEnd (() -> setShooterSpeed(RPM), this::stopHandoff);

    }

    public void stopHandoff () {
        io.stopFlywheels();
    }
    public Command stopFlywheels () {
        return this.runOnce (this::stopHandoff);
    }
    
    public boolean returnHandoffAtSetpoint () {
        return inputs.flywheelAtSpeed;
    }

    @Override
    public void periodic () {
        if (DriverStation.isDisabled()) {
            stopHandoff ();
        }
        io.updateInputs (inputs);
        Logger.processInputs(key:"Handoff", inputs);
    }
}
