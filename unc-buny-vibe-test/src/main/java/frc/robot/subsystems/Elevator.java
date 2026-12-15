package frc.robot.subsystems;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.*;

public final class Elevator extends Axis {
    private final TalonFX left;
    private final Follower follow=new Follower(RIGHT,MotorAlignmentValue.Opposed);
    public Elevator(CANBus bus) {
        super(RIGHT,bus,"Elevator",1,ELEVATOR_CAP);
        left=new TalonFX(LEFT,bus);
        var c=base(50);
        // Volts per motor turn and its derivatives. Support carriage first.
        // Measure kG hold, kS breakaway, kV speed, then kP stiffness, kD damping.
        // Leave kI (accumulated error) and kA (acceleration) zero initially.
        c.Slot0.withGravityType(GravityTypeValue.Elevator_Static)
            .withKG(0).withKS(0.1).withKV(0.12).withKA(0).withKP(0.1).withKI(0).withKD(0);
        // Conservative first profile. After gains, work toward 10 turns/s and 20 turns/s².
        c.MotionMagic.withMotionMagicCruiseVelocity(1).withMotionMagicAcceleration(2)
            .withMotionMagicJerk(0);
        configure(c);
        configured &= left.getConfigurator().apply(base(50)).isOK();
        left.hasResetOccurred();
        configured &= left.setControl(follow).isOK();
    }
    @Override public boolean sample() {
        var current=left.getStatorCurrent();
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("Elevator/LeftAmps",current.getValueAsDouble());
        boolean reset=left.hasResetOccurred();
        return super.sample() && !reset && current.getStatus().isOK()
            && current.getTimestamp().getLatency()<STALE_SEC;
    }
    @Override public boolean zero() {
        return left.setControl(follow).isOK() && super.zero();
    }
    @Override public void stop() {
        super.stop();
        left.stopMotor();
    }
    @Override public boolean move(double setpoint) {
        return left.setControl(follow).isOK() && super.move(setpoint);
    }
}
