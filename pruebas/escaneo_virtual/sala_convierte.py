"""Zona de una sala real de MuSHRoom (CC BY 4.0; iPhone con LiDAR) en el formato de la app: python sala_convierte.py <…/iphone/long_capture> <salida> <desde> <hasta> [cada=2]. Los datos no van al repositorio."""
import json,sys,numpy as np
from pathlib import Path
from PIL import Image
D=Path(sys.argv[1]);O=Path(sys.argv[2]);desde,hasta=int(sys.argv[3]),int(sys.argv[4]);paso=int(sys.argv[5]) if len(sys.argv)>5 else 2
for s in("images","sparse/0","lidar"):(O/s).mkdir(parents=True,exist_ok=True)
A=np.array([[1,0,0,0],[0,0,1,0],[0,-1,0,0],[0,0,0,1.]])
fr=sorted(json.loads((D/"transformations.json").read_text())["frames"],key=lambda f:f["file_path"])[::paso][desde:hasta]
def q(R):
    w=np.sqrt(max(0,1+R[0,0]+R[1,1]+R[2,2]))/2
    if w>1e-3:return w,(R[2,1]-R[1,2])/4/w,(R[0,2]-R[2,0])/4/w,(R[1,0]-R[0,1])/4/w
    i=np.argmax(np.diag(R));j,k=(i+1)%3,(i+2)%3;s=np.sqrt(1+R[i,i]-R[j,j]-R[k,k])*2;o=[0]*3;o[i]=s/4;o[j]=(R[j,i]+R[i,j])/s;o[k]=(R[k,i]+R[i,k])/s;return ((R[k,j]-R[j,k])/s,*o)
c=[];im=[]
# DERIVA=mm: la de ARKit, lenta, igual para el LiDAR y las fotos (0,04° por mm).
import os;dv=float(os.environ.get("DERIVA","0"))/1000;rg=np.random.default_rng(1);N=len(fr);on=lambda e:e*sum(np.sin(2*np.pi*(k*np.arange(N)[:,None]/60+rg.random(3)))/k for k in(1,2,3))/1.2;dt,dr=on(dv),on(np.radians(40*dv))
for i,f in enumerate(fr):
    n=f"{i:05}.jpg";g=Image.open(D/f["file_path"]).convert("RGB");g.save(O/"images"/n,quality=95);W,H=g.size
    z=np.asarray(Image.open(D/f["depth_file_path"])).astype(np.float32)/1000;h,w=z.shape
    z=z[((np.arange(256)+.5)*h/256).astype(int)][:,((np.arange(192)+.5)*w/192).astype(int)];(O/"lidar"/(n+".lidar")).write_bytes(z.astype('<f4').tobytes()+bytes([2])*(192*256))
    w=dr[i];G=np.eye(4);G[:3,:3]+=np.array([[0,-w[2],w[1]],[w[2],0,-w[0]],[-w[1],w[0],0]]);G[:3,:3]=np.linalg.qr(G[:3,:3])[0]*np.sign(np.diag(np.linalg.qr(G[:3,:3])[1]));P=A@np.array(f["transform_matrix"])@np.diag([1,-1,-1,1.]);P[:3,:3]=G[:3,:3]@P[:3,:3];P[:3,3]+=dt[i];T=np.linalg.inv(P);t=T[:3,3]
    c.append(f"{i+1} PINHOLE {W} {H} {f['fl_x']} {f['fl_y']} {f['cx']} {f['cy']}");im.append(" ".join(map(str,(i+1,*q(T[:3,:3]),*t,i+1,n)))+"\n")
(O/"sparse/0/cameras.txt").write_text("\n".join(c)+"\n");(O/"sparse/0/images.txt").write_text("\n".join(im)+"\n");print(len(fr),W,H)
