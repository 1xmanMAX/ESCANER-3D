"""Compara la foto 3D por capas (core/src/foto_capas.rs) con la de malla y mural (panorama.rs), en fotos apartadas a 3-11 grados de la central.
  python foto_capas.py <dataset con masks/> <escaneo.ply> <salida> <ejecutable de examples/foto_capas> [lado=1008] [distancia al sujeto=1.8] [solo]"""
import sys, os, shutil, subprocess, re, numpy as np; from pathlib import Path; from PIL import Image; from scipy import ndimage as nd
ds,malla,O,B=sys.argv[1:5]; lado=sys.argv[5] if len(sys.argv)>5 else "1008"; lejos=float(sys.argv[6]) if len(sys.argv)>6 else 1.8; solo="solo" in sys.argv; ds,O=Path(ds).resolve(),Path(O); nom=O.name; O.mkdir(parents=True,exist_ok=True)
L=[l.split() for l in open(ds/"sparse/0/images.txt") if l.strip() and l[0]!="#" and l.split()[-1].endswith(".jpg")]
def cam(l):
    w,x,y,z,*t=map(float,l[1:8]); R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]); return -R.T@np.array(t[:3]),R[2]
C=[cam(l) for l in L]; r=subprocess.run([B,ds,malla,O/"tmp",f"lado=320"],capture_output=True,text=True).stdout; c=int(re.search(r"foto (\d+)",r)[1])
P=np.array([x[0] for x in C]); suj=P[c]+C[c][1]*lejos; an=[np.degrees(np.arccos(np.clip(np.dot((P[i]-suj)/np.linalg.norm(P[i]-suj),(P[c]-suj)/np.linalg.norm(P[c]-suj)),-1,1))) for i in range(len(L))]
el=[i for i in np.argsort(an) if 3<an[i]<11 and i!=c][::2][:5]; print("central",c,"apartadas",[(int(i),round(an[i],1)) for i in el])
T=O/"sin"; shutil.rmtree(T,ignore_errors=True); (T/"sparse/0").mkdir(parents=True); os.symlink(ds/"images",T/"images"); os.symlink(ds/"masks",T/"masks"); shutil.copy(ds/"sparse/0/cameras.txt",T/"sparse/0"); open(T/"sparse/0/images.txt","w").write("".join(" ".join(l)+"\n\n" for i,l in enumerate(L) if i not in el))
r=subprocess.run([B,ds,malla,O,f"lado={lado}",f"central={c}","mira="+",".join(map(str,el))]+([] if solo else [f"hoy={T}"]),capture_output=True,text=True); print(r.stdout.strip(),r.stderr[-400:])
def ssim(a,b):
    g=lambda x:nd.gaussian_filter(x,1.5); a,b=a.astype(float),b.astype(float); A,Bb=g(a),g(b); va,vb,c=g(a*a)-A*A,g(b*b)-Bb*Bb,g(a*b)-A*Bb; return ((2*A*Bb+6.5)*(2*c+58.5))/((A*A+Bb*Bb+6.5)*(va+vb+58.5))
R={}
for i in el:
    q=Image.open(ds/"images"/L[i][-1]).convert("RGB"); mk=Image.open(ds/"masks"/L[i][-1].replace(".jpg",".png")).convert("L")
    for m in ("","hoy_"):
        f=O/f"{m}foto_{i}.png"
        if not f.exists(): continue
        v=np.asarray(Image.open(f)); h,w=v.shape[:2]; g=np.asarray(q.resize((w,h),3)).astype(float); M=np.asarray(mk.resize((w,h)))>127; al=v[...,3]>250; x=v[...,:3]*(v[...,3:]/255.); lu=[.3,.59,.11]; s=ssim(x@lu,g@lu); e=((x-g)**2).mean(2); bo=nd.binary_dilation(M,iterations=w//100)&~nd.binary_erosion(M,iterations=w//100)
        for k,z in (("todo",np.ones_like(M)),("figura",M),("borde",bo),("fondo",~M)): R.setdefault((m,k),[]).append((10*np.log10(65025/e[z].mean()),s[z].mean(),al[z].mean()))
for (m,k),v in sorted(R.items()): p=np.mean(v,0); print(f"{nom} {'HOY   ' if m else 'CAPAS '} {k:7s} PSNR {p[0]:5.1f} · SSIM {p[1]:.3f} · cubierto {100*p[2]:.1f} %")
