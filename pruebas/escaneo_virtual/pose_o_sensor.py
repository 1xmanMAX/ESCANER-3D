# ¿Es el LiDAR el que lee corto, o la cámara del láser está puesta atrás? Un sensor corto falla en proporción DENTRO de la foto (dentro=fuera). Una cámara mal puesta por la focal desplaza toda la foto por igual, en proporción a su distancia media (dentro=0, fuera≠0).
#   python pose_o_sensor.py <arkit_raw> <upsampling/…/Validation>
import sys, numpy as np
from pathlib import Path
from PIL import Image
from scipy.ndimage import maximum_filter,minimum_filter
T=[]
for R in sorted(Path(sys.argv[1]).iterdir()):
    v=R.name;U=Path(sys.argv[2])/v;tl={float(p.stem.split("_")[1]):p for p in (R/"lowres_depth").glob("*.png")};tk=np.array(sorted(tl));B=[]
    fo=[]
    for p in list((R/"lowres_wide_intrinsics").glob("*.pincam"))[::20]: fo.append(float(p.read_text().split()[2]))
    fu=[float(p.read_text().split()[2]) for p in U.rglob("*.pincam")]
    for g in sorted((U/"highres_depth").glob("*.png")):
        x=float(g.stem.split("_")[1]);j=np.abs(tk-x).argmin()
        if abs(tk[j]-x)>.02: continue
        d=np.asarray(Image.open(tl[tk[j]])).astype(float)/1000;c=np.asarray(Image.open(R/"confidence"/tl[tk[j]].name));L=np.asarray(Image.open(g)).astype(float)/1000;h,w=d.shape;H,W=L.shape
        y=((np.arange(h)+.5)*H/h).astype(int);u=((np.arange(w)+.5)*W/w).astype(int);l=L[np.ix_(y,u)]
        ok=(l>.3)&(l<4)&(c==2)&(maximum_filter(d,5)-minimum_filter(d,5)<.04*d)&(maximum_filter(l,5)-minimum_filter(np.where(l>0,l,99),5)<.04*l)
        e=(d-l)[ok];z=l[ok];q=np.abs(e-np.median(e))<.06
        if q.sum()<2000: continue
        B.append((e[q],z[q],(d[ok]+l[ok])[q]/2))
    def ols(A,b):
        s=np.linalg.lstsq(A,b,rcond=None)[0]
        for _ in range(10): r=np.abs(A@s-b);g=1/np.maximum(r,.002)**.5;s=np.linalg.lstsq(A*g[:,None],b*g,rcond=None)[0]
        return s
    zm=np.array([np.median(b[1]) for b in B]);em=np.array([np.median(b[0]) for b in B])
    # variable = media de las dos lecturas: el ruido no inclina la recta hacia un lado
    dz=np.concatenate([(b[2]-np.median(b[2]))/len(b[0])**0 for b in B]);de=np.concatenate([b[0]-np.median(b[0]) for b in B]);s=ols(np.c_[dz,np.ones(len(dz))],de)
    f=ols(np.c_[zm],em);T.append((s[0],f[0],zm,em));print(v,len(B),f"fotos | dentro {100*s[0]:+.2f} % | entre fotos {100*f[0]:+.2f} % | focal movil {np.median(fo):.1f} laser {np.median(fu) if fu else 0:.1f}")
print("mediana dentro",np.median([100*t[0] for t in T]),"entre",np.median([100*t[1] for t in T]));z=np.concatenate([t[2] for t in T]);e=np.concatenate([t[3] for t in T])
for a,b in((0,.8),(.8,1.2),(1.2,1.7),(1.7,2.2),(2.2,4)): q=(z>=a)&(z<b);print(f"z {a}-{b}: {q.sum()} fotos, {np.median(e[q])*1000:.1f} mm, {100*np.median(e[q]/z[q]):.2f} %")
