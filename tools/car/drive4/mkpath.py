import numpy as np, heapq, math, json
import cv2, yaml
MAP_YAML='/home/wheeltec/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/map/WHEELTEC.yaml'
meta=yaml.safe_load(open(MAP_YAML)); img=meta['image']
pgm=cv2.imread(img if img.startswith('/') else MAP_YAML.rsplit('/',1)[0]+'/'+img, cv2.IMREAD_GRAYSCALE)
H,W=pgm.shape; res=float(meta['resolution']); ox,oy=float(meta['origin'][0]),float(meta['origin'][1])
occ=pgm<100
distm=cv2.distanceTransform((~occ).astype(np.uint8),cv2.DIST_L2,5)*res
WPS=[(0.382,2.057),(-0.867,1.698),(-1.237,0.091),(1.899,-0.337)]
MINC=0.13
def w2c(x,y): return (H-1-int(round((y-oy)/res)), int(round((x-ox)/res)))
def c2w(r,c): return (c*res+ox, (H-1-r)*res+oy)
def plan(p,q):
    passable=distm>=MINC
    r0,c0=w2c(*p); r1,c1=w2c(*q)
    def snap(r,c):
        if passable[r,c]: return r,c
        for rad in range(1,30):
            best=None
            for dr in range(-rad,rad+1):
                for dc in range(-rad,rad+1):
                    rr,cc=r+dr,c+dc
                    if 0<=rr<H and 0<=cc<W and passable[rr,cc]:
                        dd=dr*dr+dc*dc
                        if best is None or dd<best[0]: best=(dd,rr,cc)
            if best: return best[1],best[2]
        return r,c
    r0,c0=snap(r0,c0); r1,c1=snap(r1,c1)
    INF=1e18; D=np.full((H,W),INF); D[r0,c0]=0; prev={}; pq=[(0.0,r0,c0)]
    nb=[(-1,0,1),(1,0,1),(0,-1,1),(0,1,1),(-1,-1,1.4142),(-1,1,1.4142),(1,-1,1.4142),(1,1,1.4142)]
    while pq:
        d,r,c=heapq.heappop(pq)
        if d>D[r,c]: continue
        if (r,c)==(r1,c1): break
        for dr,dc,w in nb:
            rr,cc=r+dr,c+dc
            if 0<=rr<H and 0<=cc<W and passable[rr,cc]:
                cl=distm[rr,cc]
                nd=d+w*res*(1.0+(0.40/max(cl,0.05))**3)
                if nd<D[rr,cc]: D[rr,cc]=nd; prev[(rr,cc)]=(r,c); heapq.heappush(pq,(nd,rr,cc))
    if D[r1,c1]>=INF: return None
    path=[(r1,c1)]; cur=(r1,c1)
    while cur!=(r0,c0): cur=prev[cur]; path.append(cur)
    path.reverse(); return path
def smooth(pts, win=5, iters=3):
    P=np.array(pts,dtype=float)
    for _ in range(iters):
        Q=P.copy()
        for i in range(1,len(P)-1):
            a=max(0,i-win//2); b=min(len(P),i+win//2+1)
            Q[i]=P[a:b].mean(axis=0)
        P=Q
    return P
out=[]
for i in range(3):
    p=plan(WPS[i],WPS[i+1])
    if p is None: print('leg%d NO PATH'%(i+1)); break
    pts=[c2w(r,c) for r,c in p]
    S=smooth(pts,5,3)
    # resample 0.05m
    R=[S[0]]; acc=0
    for k in range(1,len(S)):
        d=np.hypot(*(S[k]-S[k-1]))
        acc+=d
        if acc>=0.05: R.append(S[k]); acc=0
    R=np.array(R)
    # min clearance along resampled
    cl=min(distm[H-1-int(round((y-oy)/res)), int(round((x-ox)/res))] for x,y in R)
    L=sum(np.hypot(*(R[k]-R[k-1])) for k in range(1,len(R)))
    print('leg%d len %.2f min_clear %.3f pts %d' % (i+1,L,cl,len(R)))
    out.append({'leg':i+1,'goal':[WPS[i+1][0],WPS[i+1][1],None],'pts':[[round(float(x),3),round(float(y),3)] for x,y in R]})
# goal yaws from waypoints.yaml
gw={1:2.422,2:-2.635,3:-0.247}
for o in out: o['goal'][2]=gw[o['leg']]
json.dump(out,open('/tmp/route_path2.json','w'))
print('saved route_path2.json')
