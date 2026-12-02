package frc.robot.util.io.motors.pivot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.util.io.motors.Motor;
import frc.robot.util.io.motors.MotorIO;
import frc.robot.util.io.sensors.encoder.EncoderIO;
import frc.robot.util.subsystems.RobotStateHandler;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Pivot extends Motor<PivotIO, PivotIOInputsAutoLogged> {
  private Supplier<Translation3d> translationOffset;
  private Supplier<Rotation3d> rotationOffset;
  private int pitchSign;
  private final String robotComponentsKey;
  private final String setpointDegKey;

  public Pivot(String name, PivotIO io, EncoderIO encoderIO, BooleanSupplier brakeMode) {
    super(name, io, new PivotIOInputsAutoLogged(), encoderIO, brakeMode);
    io.configure(true, false);
    this.robotComponentsKey = name + "/RobotComponents";
    this.setpointDegKey = name + "/SetpointDeg";
  }

  public Pivot(String name, PivotIO io, EncoderIO encoderIO) {
    this(name, io, encoderIO, RobotStateHandler::isRobotEnabled);
  }

  public Pivot(String name, PivotIO io) {
    this(name, io, in -> {});
  }

  /**
   * Set up visualization for this mechanism.
   *
   * @param inverted Pivot inverted state. Use this to negate the pitch (Y) axis of the pivot's
   *     rotation.
   * @param offset Pivot offset. The pivot will move rotationally in the pitch (Y) axis. This can be
   *     changed by adding a yaw or roll transform. If this is set to null, visualization will be
   *     disabled.
   * @return The modified {@link Pivot} object for method chaining.
   */
  public Pivot enableVisualization(boolean inverted, Transform3d offset) {
    if (offset == null) return this;
    this.pitchSign = inverted ? -1 : 1;
    this.translationOffset = offset::getTranslation;
    this.rotationOffset = offset::getRotation;
    return this;
  }

  /**
   * Set up visualization for this mechanism with dynamic offsets.
   *
   * @param inverted Pivot inverted state. Use this to negate the pitch (Y) axis of the pivot's
   *     rotation.
   * @param translation Pivot translational offset. If this is set to null, visualization will be
   *     disabled.
   * @param rotation Pivot rotational offset. The pivot will move in the pitch (Y) axis. This can be
   *     changed by adding a yaw or roll transform. If this is set to null, rotation offset will be
   *     assumed to be zero.
   * @return The modified {@link Pivot} object for method chaining.
   */
  public Pivot enableVisualization(
      boolean inverted, Supplier<Translation3d> translation, Supplier<Rotation3d> rotation) {
    if (translation == null) return this;
    if (rotation == null) {
      rotation = () -> Rotation3d.kZero;
    }
    this.pitchSign = inverted ? -1 : 1;
    this.translationOffset = translation;
    this.rotationOffset = rotation;
    return this;
  }

  /** {@inheritDoc} */
  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(name, inputs);
    super.periodic();

    if (translationOffset != null) {
      Logger.recordOutput(
          robotComponentsKey,
          new Pose3d(
              translationOffset.get(),
              rotationOffset
                  .get()
                  .rotateBy(new Rotation3d(0, pitchSign * Math.toRadians(getPositionDeg()), 0))));
    }
  }

  public void runPosition(int slot, Angle angle) {
    if (tempCritical) return;

    io.setPosition(slot, angle);
    mode = MotorIO.MotorIOMode.POSITION_CONTROL;
    Logger.recordOutput(setpointDegKey, angle.in(Degrees));
    Logger.recordOutput(modeKey, mode);
  }

  public void runPosition(Angle angle) {
    runPosition(0, angle);
  }

  public void resetPosition(Angle newPosition) {
    io.resetPosition(newPosition);
  }

  public Angle getPosition() {
    return Degrees.of(inputs.positionDeg);
  }

  public double getPositionDeg() {
    return inputs.positionDeg;
  }

  public AngularVelocity getVelocity() {
    return DegreesPerSecond.of(inputs.velocityDegPerSec);
  }

  public double getVelocityDegPerSec() {
    return inputs.velocityDegPerSec;
  }
}
