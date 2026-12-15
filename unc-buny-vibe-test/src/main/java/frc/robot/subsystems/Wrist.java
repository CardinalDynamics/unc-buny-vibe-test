package frc.robot.subsystems;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.GravityTypeValue;

public final class Wrist extends Axis {
    public Wrist(CANBus rio) {
        super(WRIST,rio,"Wrist",360,WRIST_CAP);
        var c=base(40);
        c.Feedback.SensorToMechanismRatio=RATIO;
        // Volts per WRIST turn, not per motor turn. Confirm level and gravity sign.
        // Measure kG at level, kS breakaway, kV speed, then kP stiffness and kD damping.
        // Keep integral error and acceleration terms zero until logs justify them.
        c.Slot0.withGravityType(GravityTypeValue.Arm_Cosine)
            .withGravityArmPositionOffset(-LEVEL_DEG/360.0)
            .withKG(0).withKS(0.1).withKV(8.25).withKA(0).withKP(3).withKI(0).withKD(0);
        // First profile 9 deg/s. After tuning, work toward 0.25 turn/s and 0.5 turn/s².
        c.MotionMagic.withMotionMagicCruiseVelocity(0.025).withMotionMagicAcceleration(0.05)
            .withMotionMagicJerk(0);
        configure(c);
    }
}
