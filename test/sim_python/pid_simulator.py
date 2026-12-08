import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
from matplotlib.patches import Circle, Polygon
from matplotlib.animation import FuncAnimation

DT = .005
DEFAULT = [9.25, 0, .22, .34, .084, 2, .4, 0]

def simulate(kp, ki, kd, kvp, kvi, initial, push, speed):
    mb, l, ib, mw, iw, r = .384, .0358, .0006, .06, .000032, .0325
    N, kt, ke, R, battery, drop = 34, .0127, .0127, 6, 7.4, 1.8
    J = 6e-7 * N**2
    x = v = w = iv = ia = ref = vr = applied = delayed = vf = wf = wheel_f = 0.
    th = math.radians(initial)
    rows = []
    def clip(z, limit): return max(-limit, min(limit, z))
    def lp(old, new, hz):
        a = DT / (DT + 1/(2*math.pi*hz))
        return old + a*(new-old)
    for n in range(2401):
        t = n*DT
        target = speed if 6 <= t < 9 else 0.
        if n == 600: w += push
        vr += clip(target-vr, .8*DT)
        vf = lp(vf, v, 8); wf = lp(wf, w, 40)
        wheel_f = lp(wheel_f, v/r-w, 25)
        ev = vr-vf
        iv = clip(iv+kvi*ev*DT, math.radians(10))
        ref += clip(clip(kvp*ev+iv, math.radians(10))-ref, math.radians(60)*DT)
        e = th-ref
        ia = clip(ia+ki*e*DT, .2)
        u = clip(clip(kp*e+ia+kd*wf, 1)+.097*wheel_f, 1)
        duty = math.copysign(.30*min(abs(u)/.04,1)+.70*abs(u),u)
        duty = round(duty*1023)/1023
        rows.append([t, math.degrees(th), math.degrees(ref), v, vr, x, applied])
        if abs(th) >= math.radians(35): break
        for _ in range(10):
            voltage = math.copysign(max(0,abs(applied*battery)-drop),applied)
            rel = v/r-w
            tau = 2*(N*kt*(voltage-ke*N*rel)/R-.05*math.tanh(rel/.05))
            a = mw+mb+(iw+J)/r**2
            b = mb*l*math.cos(th)-J/r
            c = ib+mb*l*l+J
            f = tau/r+mb*l*w*w*math.sin(th)
            g = mb*9.81*l*math.sin(th)-tau
            det = a*c-b*b
            v += (f*c-b*g)/det*DT/10
            w += (a*g-b*f)/det*DT/10
            x += v*DT/10; th += w*DT/10
        applied, delayed = delayed, duty
    return np.array(rows)


def main():
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    fig.subplots_adjust(bottom=.36, hspace=.45, wspace=.32)
    robot, angle, velocity, motor = ax.flat
    sliders = []
    specs = [('Kp',0,20),('Ki',0,2),('Kd',0,1),('Kvp',0,1),('Kvi',0,.5),('Initial angle (deg)',-15,15),('Push (rad/s)',-2,2),('Speed (m/s)',-.4,.4)]
    for i, ((name,lo,hi), val) in enumerate(zip(specs, DEFAULT)):
        sliders.append(Slider(fig.add_axes([.15+(i//4)*.48,.25-(i%4)*.045,.29,.022]),name,lo,hi,valinit=val))
    run = Button(fig.add_axes([.15,.025,.16,.045]),'Run simulation')
    reset = Button(fig.add_axes([.34,.025,.12,.045]),'Reset')
    save = Button(fig.add_axes([.49,.025,.16,.045]),'Export CSV')
    status = fig.text(.5,.31,'',ha='center')
    data = simulate(*DEFAULT)
    frame = 0
    def refresh(event=None):
        nonlocal data, frame
        data = simulate(*(s.val for s in sliders)); frame=0
        t, th, ref, v, vr, x, u = data.T
        for a in (angle,velocity,motor): a.clear(); a.grid(alpha=.25); a.set_xlabel('Time (s)')
        angle.plot(t,th,label='Actual'); angle.plot(t,ref,'--',label='Reference'); angle.set_ylabel('Pitch (deg)'); angle.legend()
        velocity.plot(t,v,label='Actual'); velocity.plot(t,vr,'--',label='Reference'); velocity.set_ylabel('Speed (m/s)'); velocity.legend()
        motor.plot(t,u*100); motor.set_ylabel('Applied PWM (%)'); motor.set_ylim(-105,105)
        for a in (angle,velocity,motor): a.axvline(3,ls=':',color='gray'); a.set_xlim(0,12)
        fallen=abs(th[-1])>=35
        status.set_text(f'{"FALL LIMIT" if fallen else "Completed"} | RMS pitch error: {np.sqrt(np.mean((th-ref)**2)):.2f} deg | Final position: {x[-1]:.3f} m')
        fig.canvas.draw_idle()
    def animate(_):
        nonlocal frame
        row=data[min(frame,len(data)-1)]; t,th,_,_,_,x,_=row
        robot.clear(); robot.set_aspect('equal'); robot.set_xlim(x-.22,x+.22); robot.set_ylim(-.02,.20)
        robot.axhline(0,color='gray'); robot.axvline(x,ls=':',color='gray')
        robot.add_patch(Circle((x,.0325),.0325,facecolor='gray'))
        a=math.radians(th); corners=np.array([[-.035,0],[.035,0],[.035,.1175],[-.035,.1175]])
        rot=np.array([[math.cos(a),math.sin(a)],[-math.sin(a),math.cos(a)]])
        robot.add_patch(Polygon(corners@rot.T+[x,.0325],facecolor='steelblue',alpha=.8))
        robot.set_title(f'Robot | {t:.2f} s | {th:.2f} deg'); robot.set_xlabel('Position (m)')
        frame=min(frame+8,len(data)-1)
    def reset_all(event):
        for s in sliders: s.reset()
        refresh()
    def export(event):
        np.savetxt('pid_results.csv',data,delimiter=',',header='time_s,pitch_deg,reference_deg,speed_m_s,speed_reference_m_s,position_m,pwm_fraction',comments='')
        status.set_text('Saved pid_results.csv'); fig.canvas.draw_idle()
    run.on_clicked(refresh); reset.on_clicked(reset_all); save.on_clicked(export)
    refresh(); animation=FuncAnimation(fig,animate,interval=40,cache_frame_data=False)
    plt.show()

if __name__ == '__main__':
    main()
