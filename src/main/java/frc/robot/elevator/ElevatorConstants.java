package frc.robot.elevator;

public final class ElevatorConstants {
  public static final int leaderId = 1, followerId = 2, currentLimit = 40;
  public static final boolean leaderInverted = false, followerOpposed = true;
  public static final double gearRatio = 9.0, pulleyTeeth = 24.0, beltPitch = 0.005;
  public static final double pulleyRadius = pulleyTeeth * beltPitch / (2.0 * Math.PI);
  public static final double metersPerRotation = pulleyTeeth * beltPitch / gearRatio;
  public static final double kP = 0.1, kI = 0.0, kD = 0.0, kG = 0.0;
  public static final double minHeight = 0.0, maxHeight = 1.2, tolerance = 0.02;
  public static final double carriageMass = 0.0;

  private ElevatorConstants() {}
}
