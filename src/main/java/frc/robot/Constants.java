// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static final class ShooterConstants {
    // Hardware values from the 2024 Crescendo shooter.
    public static final int TOP_MOTOR_ID = 51;
    public static final int BOTTOM_MOTOR_ID = 52;
    public static final double MAX_RPM = 6784.0;
    public static final int CURRENT_LIMIT_AMPS = 40;
    public static final double FLYWHEEL_RPM_TOLERANCE = 100.0;
    public static final double MAX_OUTPUT_VOLTS = 10.0;

    // The 2024 code used neither motor inverted. Positive RPM is the shooting direction.
    public static final boolean TOP_INVERTED = false;
    public static final boolean BOTTOM_INVERTED = false;
    public static final double NOMINAL_VOLTAGE = 12.0;
    public static final int STATUS_PERIOD_MS = 20;
    public static final int TEMPERATURE_PERIOD_MS = 100;
    public static final int CONFIG_RETRIES = 5;

    // Initial onboard velocity gains; tune on the robot. These are not TalonFX gains.
    // PID output is duty cycle; kS is volts and kV is volts per RPM.
    public static final double KP = 25 / MAX_RPM;
    public static final double KI = 0.0;
    public static final double KD = 0.0;
    public static final double KS = 0.0;
    public static final double KV = NOMINAL_VOLTAGE / MAX_RPM;
  }

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
