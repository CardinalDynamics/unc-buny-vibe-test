package frc.robot.subsystems;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.*;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Common actuator plumbing. Wrist uses 360 display units per mechanism turn. */
public abstract class Axis extends SubsystemBase {
    protected final TalonFX motor;
    protected boolean configured;
    private final double units, cap;
    private final String key;
    private final MotionMagicVoltage request=new MotionMagicVoltage(0).withSlot(0);
    private final NeutralOut neutral=new NeutralOut();
    public double position, velocity;

    protected Axis(int id,CANBus bus,String name,double units,double cap) {
        motor=new TalonFX(id,bus);
        this.units=units; this.cap=cap; key=name+"/";
    }
    static TalonFXConfiguration base(double amps) {
        var c=new TalonFXConfiguration();
        c.MotorOutput.NeutralMode=NeutralModeValue.Brake;
        c.CurrentLimits.withStatorCurrentLimit(amps).withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimit(amps).withSupplyCurrentLimitEnable(true);
        c.Voltage.withPeakForwardVoltage(PEAK_VOLTS).withPeakReverseVoltage(-PEAK_VOLTS);
        return c;
    }
    protected void configure(TalonFXConfiguration c) {
        c.MotorOutput.Inverted=InvertedValue.Clockwise_Positive;
        c.SoftwareLimitSwitch.withForwardSoftLimitThreshold(cap/units)
            .withForwardSoftLimitEnable(true).withReverseSoftLimitThreshold(0)
            .withReverseSoftLimitEnable(true);
        configured=motor.getConfigurator().apply(c).isOK();
        motor.hasResetOccurred();
    }
    public boolean sample() {
        var p=motor.getPosition();
        var v=motor.getVelocity();
        position=p.getValueAsDouble()*units;
        velocity=v.getValueAsDouble()*units;
        SmartDashboard.putNumber(key+"Actual",position);
        SmartDashboard.putNumber(key+"Velocity",velocity);
        SmartDashboard.putNumber(key+"Amps",motor.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber(key+"Volts",motor.getMotorVoltage().getValueAsDouble());
        boolean reset=motor.hasResetOccurred();
        return configured && !reset && p.getStatus().isOK() && v.getStatus().isOK()
            && p.getTimestamp().getLatency()<STALE_SEC && v.getTimestamp().getLatency()<STALE_SEC
            && Double.isFinite(position) && Double.isFinite(velocity);
    }
    public boolean zero() {
        return motor.setPosition(0).isOK();
    }
    public boolean move(double setpoint) {
        if (!(setpoint>=0 && setpoint<=cap)) return false;
        SmartDashboard.putNumber(key+"Target",setpoint);
        return motor.setControl(request.withPosition(setpoint/units)).isOK();
    }
    public void stop() { motor.setControl(neutral); }
}
