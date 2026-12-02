import math, json, os, time
import numpy as np, rclpy, tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.time import Time

LEGS=json.load(open('/tmp/route_path2.json'))
VMAX=0.05; VMIN=0.02
# body outline in laser frame (laser at +0.0316 x of base_link; body 0.266x0.184 chassis, wheels y +-0.114)
ENV_XMIN=-0.167; ENV_XMAX=0.100; ENV_Y=0.116
MARGIN_STOP_F=0.06; MARGIN_STOP_S=0.03

class C(Node):
    def __init__(self):
        super().__init__('drive_v4')
        self.scan=None
        self.create_subscription(LaserScan,'/scan',self.cb,qos_profile_sensor_data)
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.tf=tf2_ros.Buffer(); self.tl=tf2_ros.TransformListener(self.tf,self)
    def cb(self,m): self.scan=m

def norm(a): return math.atan2(math.sin(a),math.cos(a))

def env_r(a):
    c=math.cos(a); s=math.sin(a)
    tx=(ENV_XMAX/c) if c>1e-6 else ((ENV_XMIN/c) if c<-1e-6 else 1e9)
    ty=(ENV_Y/s) if s>1e-6 else ((-ENV_Y/s) if s<-1e-6 else 1e9)
    return min(tx,ty)

def clearances(m):
    cf=9.0; cl=9.0; cr=9.0; call=9.0
    for i,rr in enumerate(m.ranges):
        if not (math.isfinite(rr) and 0.04<rr<6.0): continue
        a=m.angle_min+i*m.angle_increment
        a=math.atan2(math.sin(a),math.cos(a))
        clr=rr-env_r(a)
        if abs(a)<=1.0: cf=min(cf,clr)
        if 1.0<a<=2.1: cl=min(cl,clr)
        if -2.1<=a<-1.0: cr=min(cr,clr)
        call=min(call,clr)
    return cf,cl,cr,call

def main():
    rclpy.init(); c=C()
    t0=time.time()
    while c.scan is None and time.time()-t0<8: rclpy.spin_once(c,timeout_sec=0.1)
    def pose():
        try:
            t=c.tf.lookup_transform('map','base_footprint',Time())
            q=t.transform.rotation
            return t.transform.translation.x,t.transform.translation.y,2*math.atan2(q.z,q.w)
        except Exception: return None
    p=None; tries=0
    while p is None and tries<200: rclpy.spin_once(c,timeout_sec=0.1); p=pose(); tries+=1
    if p is None: print('NO_POSE'); return
    print('V4 start pose %.2f %.2f %.0f' % (p[0],p[1],math.degrees(p[2])), flush=True)
    e_lp=0.0
    for leg in range(int(os.environ.get('START_LEG','0')), len(LEGS)):
        P=np.array(LEGS[leg]['pts'],dtype=np.float64)
        goal=LEGS[leg]['goal']
        print('=== leg %d goal (%.2f,%.2f)' % (leg+1,goal[0],goal[1]), flush=True)
        leg_t0=time.time(); idx_prev=0; stuck=0; last_tick=0.0
        while True:
            rclpy.spin_once(c,timeout_sec=0.05)
            p=pose()
            if p is None: continue
            x,y,yaw=p
            lo=max(0,idx_prev-20); hi=min(len(P),idx_prev+45)
            d=np.hypot(P[lo:hi,0]-x,P[lo:hi,1]-y); k=int(np.argmin(d))+lo; dn=float(np.min(d))
            if dn>0.5:
                d2=np.hypot(P[:,0]-x,P[:,1]-y); k=int(np.argmin(d2)); dn=float(np.min(d2))
            idx_prev=k
            k2=min(k+4,len(P)-1); k1=max(0,k-2)
            tx=P[k2,0]-P[k1,0]; ty=P[k2,1]-P[k1,1]
            tn=math.hypot(tx,ty)+1e-9; tx/=tn; ty/=tn
            path_h=math.atan2(ty,tx)
            # signed lateral error: + means car is left of path
            ex=x-P[k,0]; ey=y-P[k,1]
            e=-(ex*ty-ey*tx)
            e_lp=0.6*e_lp+0.4*max(-0.3,min(0.3,e))
            psi=norm(path_h-yaw)
            rem=float(np.hypot(P[-1,0]-x,P[-1,1]-y))
            # upcoming bend over next 0.30 m
            j=min(k+1,len(P)-1); acc=0.0
            while j<len(P)-1 and acc<0.30:
                acc+=math.hypot(P[j+1,0]-P[j,0],P[j+1,1]-P[j,1]); j+=1
            j2=min(j+3,len(P)-1)
            bend=abs(norm(math.atan2(P[j2,1]-P[j,1],P[j2,0]-P[j,0])-path_h)) if j2>j else 0.0
            cf,cl,cr,call=clearances(c.scan)
            tw=Twist()
            if rem<0.14 and k>=len(P)-4:
                raw=min([r for r in c.scan.ranges if math.isfinite(r) and 0.04<r<6.0]+[9.0])
                if raw<0.24:
                    print('ALIGN_SKIP rawmin %.2f' % raw, flush=True)
                    c.pub.publish(Twist()); print('leg %d ARRIVED (%.2f,%.2f,%.0f)' % (leg+1,x,y,math.degrees(yaw)), flush=True)
                    for _ in range(10): c.pub.publish(Twist()); rclpy.spin_once(c,timeout_sec=0.02)
                    break
                err=norm(goal[2]-yaw)
                if abs(err)>0.15:
                    tw.angular.z=0.30 if err>0 else -0.30; tw.linear.x=0.0
                else:
                    c.pub.publish(Twist()); print('leg %d ARRIVED (%.2f,%.2f,%.0f)' % (leg+1,x,y,math.degrees(yaw)), flush=True)
                    for _ in range(10): c.pub.publish(Twist()); rclpy.spin_once(c,timeout_sec=0.02)
                    break
                c.pub.publish(tw); continue
            if cf<MARGIN_STOP_F or min(cl,cr)<MARGIN_STOP_S:
                tw.linear.x=0.0
                tw.angular.z = -0.30 if (cl<cr) else 0.30
                stuck+=1
                if stuck%15==0: print('GUARD cf%.2f cl%.2f cr%.2f'%(cf,cl,cr), flush=True)
                if stuck>150:
                    rear=min([r for i,r in enumerate(c.scan.ranges) if math.isfinite(r) and 0.04<r<6.0 and abs(math.atan2(math.sin(c.scan.angle_min+i*c.scan.angle_increment),math.cos(c.scan.angle_min+i*c.scan.angle_increment)))>2.2]+[9.0])
                    if rear>0.20:
                        print('ESCAPE reverse', flush=True)
                        tw.linear.x=-0.03; tw.angular.z=0.0
                        for _ in range(12): c.pub.publish(tw); rclpy.spin_once(c,timeout_sec=0.05)
                    else:
                        print('STUCK_ABORT leg %d (%.2f,%.2f) cf%.2f cl%.2f cr%.2f'%(leg+1,x,y,cf,cl,cr), flush=True)
                        for _ in range(10): c.pub.publish(Twist())
                        return
                    stuck=0
            else:
                sc=1.0
                if cf<0.10: sc=0.45
                elif cf<0.20: sc=0.65
                elif cf<0.35: sc=0.85
                if min(cl,cr)<0.06: sc*=0.6
                elif min(cl,cr)<0.10: sc*=0.8
                if abs(psi)>0.5: sc*=0.7
                if bend>0.7: sc*=0.65
                elif bend>0.4: sc*=0.85
                wz=-1.6*e_lp+1.1*psi
                if min(cl,cr)<0.30:
                    wz+=max(-0.20,min(0.20,1.5*(cl-cr)))
                wz=max(-0.40,min(0.40,wz))
                tw.angular.z=wz
                tw.linear.x=max(VMIN,VMAX*sc*(1.0-0.35*min(1.0,abs(psi)/1.2)))
                stuck=max(0,stuck-3)
            c.pub.publish(tw)
            now=time.time()
            if now-last_tick>1.0:
                last_tick=now
                print('  t=%5.1f leg%d %3d/%3d pose(%.2f,%.2f,%.0f) rem=%.2f e=%.2f psi=%.0f cf%.2f cl%.2f cr%.2f v=%.2f w=%.2f' %
                      (now-t0,leg+1,k,len(P),x,y,math.degrees(yaw),rem,e,math.degrees(psi),cf,cl,cr,tw.linear.x,tw.angular.z), flush=True)
            if time.time()-leg_t0>420:
                print('LEG_TIMEOUT %d'%(leg+1), flush=True)
                for _ in range(10): c.pub.publish(Twist())
                return
    print('ROUTE_DONE', flush=True)
    for _ in range(20): c.pub.publish(Twist()); rclpy.spin_once(c,timeout_sec=0.02)

if __name__=='__main__': main()
