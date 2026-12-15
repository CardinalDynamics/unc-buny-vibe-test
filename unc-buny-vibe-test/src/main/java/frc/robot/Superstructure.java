package frc.robot;

import static frc.robot.Constants.*;
import static frc.robot.ConeLogic.*;
import com.ctre.phoenix6.CANBus;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.subsystems.*;
import java.util.ArrayList;

/** One continuous command arbitrates all posture requests and the independent RT override. */
public final class Superstructure extends SubsystemBase {
    private final Elevator elevator;
    private final Wrist wrist;
    private final Intake intake;
    private final LEDs lights;
    private final XboxController pad;
    private final ConeLogic logic=new ConeLogic();
    private Motion motion;
    private Motion.Feedback feedback;
    private Pose previousGoal;
    private boolean referenced, confirming, healthy, previousConfirm, armedTest, fault, timeoutHold;
    private double verifyAt, initialE, initialW;
    private String reason="Check alignment marks";
    private static final String CONFIRM="Pit/ConfirmMarks";
    private final boolean automatic=COORDINATED && ELEVATOR && WRIST_ENABLED && INTAKE;

    public Superstructure(XboxController controller,CANBus bus,CANBus rio) {
        pad=controller;
        elevator=ELEVATOR ? new Elevator(bus) : null;
        wrist=WRIST_ENABLED ? new Wrist(rio) : null;
        intake=INTAKE ? new Intake(rio) : null;
        lights=LEDS ? new LEDs(bus) : null;
        SmartDashboard.putBoolean(CONFIRM,false);
        SmartDashboard.putBoolean("Pit/Coordinated",automatic);
        SmartDashboard.putBoolean("Pit/AxisTest",!COORDINATED && (ELEVATOR ^ WRIST_ENABLED));
    }

    public Command coordinator() {
        var owners=new ArrayList<Subsystem>();
        owners.add(this);
        if (elevator!=null) owners.add(elevator);
        if (wrist!=null) owners.add(wrist);
        if (intake!=null) owners.add(intake);
        if (lights!=null) owners.add(lights);
        // Must continue sampling while disabled. Only teleop with a connected pad permits output.
        return Commands.runEnd(this::cycle,this::stop,owners.toArray(Subsystem[]::new))
            .ignoringDisable(true);
    }
    private void stopAxes() {
        previousGoal=null;
        if (elevator!=null) elevator.stop();
        if (wrist!=null) wrist.stop();
        motion=null;
        armedTest=false;
    }
    public void stop() {
        stopAxes();
        if (intake!=null) intake.setVoltage(0);
        logic.update(Timer.getFPGATimestamp(),0,Double.NaN,false,0,0);
    }
    private void fail(String message) {
        fault=true;
        timeoutHold=false;
        reason=message;
        referenced=confirming=false;
        stopAxes();
    }
    private void checkReference(double now) {
        healthy=(elevator==null || elevator.sample()) & (wrist==null || wrist.sample());
        feedback=new Motion.Feedback(elevator==null ? 0 : elevator.position,
            wrist==null ? 0 : wrist.position,elevator==null ? 0 : elevator.velocity,
            wrist==null ? 0 : wrist.velocity);
        boolean requested=SmartDashboard.getBoolean(CONFIRM,false);
        boolean edge=requested && !previousConfirm;
        previousConfirm=requested;
        if (requested) SmartDashboard.putBoolean(CONFIRM,false);
        if (elevator==null && wrist==null) { reason="Axes off"; return; }
        if (!healthy) { fail("Axis feedback, reset or configuration fault"); return; }
        if (confirming && (!DriverStation.isDisabled() || !feedback.slow())) {
            fail("Reference interrupted"); return;
        }
        if (confirming && now>=verifyAt) {
            confirming=false;
            if (Math.abs(feedback.e())>0.05 || Math.abs(feedback.w())>0.25) {
                fail("Zero readback failed"); return;
            }
            referenced=true;
            fault=false;
            reason="Referenced";
        }
        // A restored NetworkTables value alone must never zero the mechanisms after a restart.
        if (edge && DriverStation.isDisabled() && feedback.slow() && !confirming
                && pad.isConnected() && pad.getBackButton()) {
            referenced=false;
            boolean ok=(elevator==null || elevator.zero()) & (wrist==null || wrist.zero());
            if (!ok) { fail("Zero write failed"); return; }
            confirming=true;
            verifyAt=now+0.25;
            reason="Checking zeros";
        }
    }
    private int buttons() {
        return (pad.getAButton()?A:0) | (pad.getBButton()?B:0) | (pad.getXButton()?X:0)
            | (pad.getYButton()?Y:0) | (pad.getLeftBumperButton()?LB:0)
            | (pad.getRightBumperButton()?RB:0) | (pad.getLeftTriggerAxis()>TRIGGER?LT:0)
            | (pad.getRightTriggerAxis()>TRIGGER?RT:0);
    }
    private void move(double now,Pose goal) {
        // Sensor loss during pickup cancels the pose. Freeze where we are until a fresh request.
        if (previousGoal!=null && goal==null) motion=null;
        previousGoal=goal;
        if (timeoutHold) {
            if (!Motion.inside(feedback.e(),feedback.w(),ELEVATOR_CAP,WRIST_CAP)
                    || (elevator!=null && !elevator.move(initialE))
                    || (wrist!=null && !wrist.move(initialW))) fail("Fault hold lost");
            return;
        }
        if (motion==null) {
            motion=new Motion();
            initialE=Math.min(ELEVATOR_CAP,Math.max(0,feedback.e()));
            initialW=Math.min(WRIST_CAP,Math.max(0,feedback.w()));
        }
        double e=initialE,w=initialW;
        if (automatic && goal!=null) { e=goal.elevator; w=goal.wrist; }
        if (!COORDINATED && (ELEVATOR ^ WRIST_ENABLED)) {
            // Hold D-pad up for a short test. Release returns to the measured enable pose.
            if (pad.getPOV()!=0) armedTest=true;
            if (armedTest && pad.getPOV()==0 && !pad.getAButton()) {
                if (ELEVATOR) e=ELEVATOR_TEST_ROT;
                else w=WRIST_TEST_DEG;
            }
        }
        var t=motion.step(now,feedback,e,w,ELEVATOR_CAP,WRIST_CAP);
        SmartDashboard.putString("Motion/Phase",t.phase().name());
        if (t.phase()==Motion.Phase.FAULT) {
            if (!Motion.inside(feedback.e(),feedback.w(),ELEVATOR_CAP,WRIST_CAP)
                    || !Motion.inside(e,w,ELEVATOR_CAP,WRIST_CAP)) {
                fail("Axis outside bounds"); return;
            }
            // Tracking timed out with good in-range feedback. Stop advancing and hold.
            timeoutHold=true;
            fault=true;
            reason="Motion timeout - disable and check mechanism";
            initialE=feedback.e();
            initialW=feedback.w();
        }
        if ((elevator!=null && !elevator.move(timeoutHold ? initialE : t.e()))
                || (wrist!=null && !wrist.move(timeoutHold ? initialW : t.w()))) {
            fail("Axis request failed");
        }
    }
    private void cycle() {
        double now=Timer.getFPGATimestamp();
        checkReference(now);
        boolean active=DriverStation.isTeleopEnabled() && pad.isConnected();
        if (!active && timeoutHold) fail("Check mechanism and reconfirm marks");
        boolean axes=elevator!=null || wrist!=null;
        boolean allowed=active && (!axes || referenced);
        double distance=intake==null ? Double.NaN : intake.distance();
        var out=logic.update(now,active ? buttons() : 0,distance,allowed && !fault,
            automatic ? ELEVATOR_CAP : 0,automatic ? WRIST_CAP : 0);
        if (allowed && axes) move(now,out.goal());
        else { stopAxes(); SmartDashboard.putString("Motion/Phase","INHIBITED"); }
        if (intake!=null) intake.setVoltage(allowed && !fault ? out.volts() : 0);
        if (lights!=null) lights.show(out.light());
        SmartDashboard.putBoolean("Pit/Referenced",referenced);
        SmartDashboard.putString("Pit/Status",reason);
        SmartDashboard.putBoolean("Cone/Held",out.held());
        SmartDashboard.putString("Cone/LED",out.light().name());
        SmartDashboard.putString("Motion/Goal",out.goal()==null ? "No preset" : out.goal().name());
        SmartDashboard.putNumber("Motion/ReturnSec",Double.isNaN(out.deadline()) ? -1 : out.deadline()-now);
    }
}
