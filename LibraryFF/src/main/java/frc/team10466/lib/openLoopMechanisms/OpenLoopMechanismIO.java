package frc.team10466.lib.openLoopMechanisms;



public interface OpenLoopMechanismIO {

    public static class OpenLoopMechanismIOInputs{
        public double velocityRpm;
        public double appliedVolts;
        public double currentAmps;
    }

    default void updateInputs(OpenLoopMechanismIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void stop() {}
} 
