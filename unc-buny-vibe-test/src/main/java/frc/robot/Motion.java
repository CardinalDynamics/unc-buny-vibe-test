package frc.robot;

import static frc.robot.Constants.*;

/** Targets in elevator motor turns and physical wrist degrees. */
public final class Motion {
    public enum Phase { STOPPING, ELEVATOR, WRIST, HOLD, FAULT }
    public record Feedback(double e, double w, double ev, double wv) {
        public boolean slow() { return Math.abs(ev)<=E_SLOW && Math.abs(wv)<=W_SLOW; }
    }
    public record Target(double e, double w, Phase phase) {}
    private double e,w,goalE,goalW,start,settled;
    private Phase phase=Phase.HOLD;
    private boolean up, initialized;
    private void enter(Phase p,double now) {
        phase=p;
        start=now;
        settled=Double.NaN;
    }
    public static boolean inside(double e,double w,double ec,double wc) {
        return e>=0 && w>=0 && e<=ec && w<=wc && ec<=ELEVATOR_MAX && wc<=WRIST_MAX;
    }
    public Target step(double now, Feedback f, double ge,double gw,double ec,double wc) {
        if (phase==Phase.FAULT || !inside(ge,gw,ec,wc) ||
            !Double.isFinite(f.ev) || !Double.isFinite(f.wv) ||
            !(f.e>=-0.05 && f.e<=Math.min(ec+0.1,ELEVATOR_MAX) &&
                f.w>=-0.25 && f.w<=Math.min(wc+0.5,WRIST_MAX))) {
            phase=Phase.FAULT;
            return new Target(0,0,phase);
        }
        if (!initialized || ge!=goalE || gw!=goalW) {
            initialized=true;
            goalE=ge; goalW=gw;
            e=Math.min(ec,Math.max(0,f.e)); w=Math.min(wc,Math.max(0,f.w));
            enter(Phase.STOPPING,now);
        }
        if (phase!=Phase.HOLD && now-start>MOVE_TIMEOUT) enter(Phase.FAULT,now);
        boolean ready=f.slow() && Math.abs(e-f.e)<=E_TOL && Math.abs(w-f.w)<=W_TOL;
        if (!ready) settled=Double.NaN;
        else if (Double.isNaN(settled)) settled=now;
        else if (now-settled>=SETTLE_SEC) {
            switch(phase) {
                case STOPPING -> {
                    up=goalE>f.e;
                    if (Math.abs(goalE-f.e)<0.0001) { e=goalE; w=goalW; enter(Phase.WRIST,now); }
                    else if (up) { e=goalE; enter(Phase.ELEVATOR,now); }
                    else { w=goalW; enter(Phase.WRIST,now); }
                }
                case ELEVATOR -> {
                    w=goalW;
                    enter(up ? Phase.WRIST : Phase.HOLD,now);
                }
                case WRIST -> {
                    e=goalE;
                    enter(up ? Phase.HOLD : Phase.ELEVATOR,now);
                }
                default -> { }
            }
        }
        return new Target(e,w,phase);
    }
}
