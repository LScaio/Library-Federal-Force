package frc.team10466.lib.positionMechanisms;



public interface PositionMechanismIO {

    public static class PositionMechanismIOInputs {
        public double position;
        public double velocityMetersPerSec;
        public double appliedVolts;
        public double currentAmps;
    }

    default void updateInputs(PositionMechanismIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void stop() {}
}
