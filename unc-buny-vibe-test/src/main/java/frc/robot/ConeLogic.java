package frc.robot;

import static frc.robot.Constants.*;
import static frc.robot.Constants.Pose.*;

/** One deterministic decision per snapshot. No HAL, CAN or scheduler dependencies. */
public final class ConeLogic {
    public static final int LB=1, LT=2, RB=4, B=8, X=16, Y=32, A=64, RT=128;
    private static final int PICKUPS=LB|LT|RB, POSES=PICKUPS|B|X|Y;
    public enum Light { OFF, RED, FLASH, GREEN }
    public record Output(Pose goal, boolean held, double volts, Light light, double deadline) {}
    private Pose goal; // null means hold measured enable pose
    private int previous;
    private double since=Double.NaN, deadline=Double.NaN;
    private boolean held, lastValid, running;
    private void choose(Pose next) {
        if (next!=goal) { goal=next; deadline=Double.NaN; }
    }
    public Output update(double now, int buttons, double distance, boolean enabled,
                         double eCap, double wCap) {
        boolean valid=Double.isFinite(distance) && distance>0;
        boolean old=held;
        if (!valid || distance>=THRESHOLD) {
            since=Double.NaN;
            held=false;
        } else {
            if (Double.isNaN(since)) since=now;
            held=now+1e-9>=since+DEBOUNCE_SEC;
        }
        boolean departed=valid && lastValid && old && !held;
        lastValid=valid;
        int edge=running ? buttons & ~previous & POSES : 0;
        int released=previous & ~buttons;
        previous=buttons;
        // Suppress RT held across an enable or controller reconnect.
        if (!enabled || !running) rtArmed=false;
        if ((buttons&RT)==0) rtArmed=true;
        running=enabled;
        if (!enabled) {
            goal=null;
            deadline=Double.NaN;
        } else {
            if (held || !valid) deadline=Double.NaN;
            if (departed && goal!=null && goal.score()) deadline=now+SCORE_STOW_DELAY_SEC;
            if ((buttons&A)!=0) choose(STOW);
            else if (goal!=null && goal.pickup() && !valid) choose(null); // cancel, no blind stow
            else if (goal!=null && goal.pickup() && held) choose(STOW);
            else {
                Pose next=switch(edge) {
                    case LB -> TIPPED;
                    case LT -> STANDING;
                    case RB -> HUMAN;
                    case B -> LOW;
                    case X -> MEDIUM;
                    case Y -> HIGH;
                    default -> null;
                };
                if (next!=null && next.elevator<=eCap && next.wrist<=wCap
                        && (!next.pickup() || (valid && !held))) choose(next);
                if (goal==TIPPED && (released&LB)!=0) choose(TRANSFER);
                if ((goal==STANDING && (released&LT)!=0) ||
                    (goal==HUMAN && (released&RB)!=0)) choose(STOW);
                if (now>=deadline) choose(STOW);
            }
        }
        double volts=0;
        if (enabled) {
            if (rtArmed && (buttons&RT)!=0) volts=EJECT_V;
            else if (held) volts=HOLD_V;
            else if (valid && goal!=null && goal.pickup()) volts=PICKUP_V;
        }
        Light light=!valid ? Light.OFF : held ? Light.GREEN :
            enabled && (buttons&PICKUPS)!=0 ? Light.FLASH : Light.RED;
        return new Output(goal,held,volts,light,deadline);
    }
    private boolean rtArmed;
}
