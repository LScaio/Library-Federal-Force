package frc.team10466.lib.velocityMechanisms;

public interface VelocityMechanismIO {

    public static class VelocityMechanismIOInputs{
        public double velocityRpm;
        public double appliedVolts;
        public double currentAmps;
    }
    
    default void updateInputs(VelocityMechanismIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void stop() {}
} 
