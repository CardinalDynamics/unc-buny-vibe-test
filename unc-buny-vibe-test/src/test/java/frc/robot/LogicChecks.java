package frc.robot;

import static frc.robot.Constants.*;
import static frc.robot.Constants.Pose.*;
import static frc.robot.ConeLogic.*;
import static frc.robot.Motion.*;

/** Standalone Java 17 checks. No HAL, robot or external jars required. */
public final class LogicChecks {
    private static int count;
    private static final double EMPTY=.254, CONE=.20;
    private static void check(boolean ok,String label) {
        if (!ok) throw new AssertionError(label);
        count++;
    }
    private static ConeLogic start() {
        ConeLogic c=new ConeLogic();
        c.update(0,0,EMPTY,true,60,140);
        return c;
    }
    private static Output tick(ConeLogic c,int ms,int keys,double d) {
        return c.update(ms/1000.0,keys,d,true,60,140);
    }
    public static void main(String[] args) {
        count=0;
        var c=start();
        check(tick(c,10,0,EMPTY).goal()==null,"enable holds");
        check(tick(c,20,LB,EMPTY).goal()==TIPPED,"tip");
        check(tick(c,30,LB,EMPTY).light()==Light.FLASH,"flash");
        var o=tick(c,40,0,EMPTY);
        check(o.goal()==TRANSFER && o.volts()==-5 && o.light()==Light.RED,"transfer");
        tick(c,50,0,CONE);
        check(!tick(c,149,0,CONE).held(),"99 ms");
        check(!tick(c,150,0,THRESHOLD).held(),"strict threshold");
        tick(c,160,0,CONE);
        o=tick(c,260,0,CONE);
        check(o.held() && o.goal()==STOW && o.volts()==-1 && o.light()==Light.GREEN,"100 ms capture");
        for (int key:new int[]{LB,LT,RB}) {
            c=start();
            tick(c,10,key,CONE);
            check(tick(c,110,key,CONE).goal()==STOW,"capture while held");
            check(tick(c,120,key|RT,CONE).volts()==8,"extract occupied");
            check(tick(c,130,key,EMPTY).volts()==0,"clear");
            check(tick(c,140,key,EMPTY).goal()==STOW,"lockout");
            tick(c,150,0,EMPTY);
            check(tick(c,160,key,EMPTY).volts()==-5,"rearmed");
            check(tick(c,170,0,EMPTY).goal()==(key==LB?TRANSFER:STOW),"release");
        }
        for (int key:new int[]{LB,LT,RB,B,X,Y}) {
            c=start();
            var p=tick(c,10,key,EMPTY).goal();
            o=tick(c,20,key|RT,EMPTY);
            check(o.volts()==8 && o.goal()==p,"RT independent");
            check(tick(c,30,key|RT|A,EMPTY).goal()==STOW,"A wins");
            check(tick(c,40,A|RT,EMPTY).volts()==8,"RT with A");
        }
        c=start();
        tick(c,10,LB,EMPTY);
        check(tick(c,20,Y|LB,EMPTY).goal()==HIGH,"interrupt intake");
        check(tick(c,30,0,EMPTY).goal()==HIGH,"old release ignored");
        check(tick(c,2000,Y,EMPTY).goal()==HIGH,"empty stays and repeat ignored");
        tick(c,2010,0,CONE); tick(c,2110,0,CONE);
        tick(c,2200,RT,EMPTY);
        check(tick(c,2949,0,EMPTY).goal()==HIGH,"749 ms");
        check(tick(c,2950,0,EMPTY).goal()==STOW,"750 ms");
        c=start();
        tick(c,10,B,CONE); tick(c,110,0,CONE); tick(c,120,0,EMPTY);
        tick(c,130,0,CONE); tick(c,230,0,CONE);
        check(tick(c,900,0,CONE).goal()==LOW,"recapture");
        tick(c,910,0,EMPTY); tick(c,920,X,EMPTY);
        check(tick(c,1700,0,EMPTY).goal()==MEDIUM,"new score cancels");
        tick(c,1800,0,CONE); tick(c,1900,0,CONE);
        check(tick(c,1910,0,Double.NaN).light()==Light.OFF,"invalid");
        tick(c,1920,0,EMPTY);
        check(tick(c,3000,0,EMPTY).goal()==MEDIUM,"no synthetic departure");
        c.update(4,Y|RT,EMPTY,false,60,140);
        o=tick(c,4010,Y|RT,EMPTY);
        check(o.goal()==null && o.volts()==0,"enable suppresses held requests");
        c=start();
        check(c.update(.01,Y,EMPTY,true,1,5).goal()==null,"caps");
        check(tick(c,20,B|X,EMPTY).goal()==null,"conflict");
        check(tick(c,30,RB,EMPTY).goal()==HUMAN,"HP");
        o=tick(c,40,RB,Double.NaN);
        check(o.goal()==null && o.volts()==0,"lost range cancels intake without blind stow");
        check(tick(c,50,RB,EMPTY).goal()==null,"stale button after invalid");
        check(tick(c,60,RT,Double.NaN).volts()==8,"manual ejection on invalid range");
        for (var p:Pose.values()) check(inside(p.elevator,p.wrist,60,140),"pose "+p);
        check(!inside(61,0,60,140) && !inside(0,141,60,140) &&
            !inside(Double.NaN,0,60,140) && !inside(0,-1,60,140),"bounds");
        var m=new Motion();
        var zero=new Feedback(0,0,0,0);
        m.step(0,zero,59.34,139,60,140);
        var t=m.step(.1,zero,59.34,139,60,140);
        check(t.e()==59.34 && t.w()==0,"up elevator first");
        check(m.step(.2,new Feedback(59.3,0,3,0),59.34,139,60,140).w()==0,"moving");
        var up=new Feedback(59.34,0,0,0);
        m.step(.3,up,59.34,139,60,140);
        check(m.step(.4,up,59.34,139,60,140).w()==139,"release wrist");
        var high=new Feedback(59.34,139,0,0);
        m.step(.5,high,0,0,60,140);
        t=m.step(.6,high,0,0,60,140);
        check(t.e()==59.34 && t.w()==0,"down wrist first");
        m.step(.7,up,0,0,60,140);
        check(m.step(.8,up,0,0,60,140).e()==0,"release elevator");
        t=m.step(.9,new Feedback(30,0,-1,0),50,139,60,140);
        check(t.phase()==Phase.STOPPING && t.e()==30 && t.w()==0,"retarget from measurement");
        check(m.step(12,zero,50,139,60,140).phase()==Phase.FAULT,"timeout");
        check(new Motion().step(0,zero,61,0,60,140).phase()==Phase.FAULT,"bad request");
        System.out.println("PASS: "+count+" cone and motion checks");
    }
}
