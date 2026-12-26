"""Techo de la malla final: ejecuta malladores de referencia con los mismos mapas de profundidad y mide como ajuste.py.
  python superficies.py <captura> lidar|exacta <paso en m> <métodos> --nucleo libescaner_core.so --bin <carpeta con colmap y ReconstructMesh> --salida <carpeta>
Métodos, separados por comas: tsdf, poisson (pip install open3d), delaunay (COLMAP, BSD), openmvs (AGPL: aquí solo se ejecuta como programa aparte), y
nubetsdf para partir de los puntos del TSDF en vez de las medidas (antes hay que pasar tsdf). Referencias: micromamba create -c conda-forge colmap openmvs;
el colmap 3.9.1 de Ubuntu 24.04 se cuelga. exacta = profundidad de Blender con 1 mm de ruido y poses reales; lidar = LiDAR simulado con 3 mm de deriva."""
import argparse, os, shutil, struct, subprocess, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve(); __file__ = str(AQUI.with_name("ajuste.py"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("tipo", choices=["lidar", "exacta"]); ap.add_argument("paso", type=float); ap.add_argument("metodos")
ap.add_argument("--nucleo", required=True); ap.add_argument("--bin", default=""); ap.add_argument("--salida", required=True); o = ap.parse_args()
sys.path.insert(0, str(AQUI.parent)); SAL = Path(o.salida).resolve(); SAL.mkdir(parents=True, exist_ok=True)
exec(compile(AQUI.with_name("ajuste.py").read_text().split('\nif __name__ == "__main__"')[0], __file__, "exec"))
L = core(o.nucleo); PESO, MOTAS, PLANO = 0.5, 150, -1; B = o.bin.rstrip("/") + "/" if o.bin else ""
class A: objeto=True; voxel=.005
a=A()
def entrada(cap, tipo):
    """depths, conf|None, poses usadas, k (de la foto entera), verdad"""
    D=Path(o.captura); k,P,de,ph,ark,fu=carga(D,D/"app",L)
    if tipo=="lidar": return D,[x for x in fu["LiDAR"][0]],[x for x in fu["LiDAR"][1]],ark,k,ph,de,P
    r=np.random.default_rng(9); d=[np.where((x>0)&(x<5),x+r.normal(0,.001,x.shape),0).astype(np.float32) for x in de]
    return D,d,None,P,k,ph,de,P
def fila(cap,tipo,nombre,r,seg=0,nt=0):
    s=f"{cap:11s} {tipo:6s} {nombre:28s} forma {r['forma_medio']:5.2f} p95 {r['forma_p95']:5.2f} a5 {r['forma_cub5']:5.1f} a2 {r['forma_cub2']:5.1f} | {seg:5.1f} s {nt//1000} mil"; print(s,flush=True); open(SAL/"tabla.txt","a").write(s+"\n")

cap,tipo,paso=Path(o.captura).name,o.tipo,o.paso; que=o.metodos.split(","); (Path(o.captura)/"app").mkdir(exist_ok=True)
D,d,c,T,k,ph,de,P=entrada(cap,tipo); mide=medidor(D,de,P,k,.005); H,W=ph[0].shape[:2]
if "tsdf" in que:
    a.voxel=paso; t0=time.time(); v,t,_=scan(L,list(zip(d,c or [None]*len(d),ph,T)),k,paso,SAL/"tsdf.ply"); seg=time.time()-t0; fila(cap,tipo,f"TSDF objeto {paso*1000:g} mm",mide(v,t),seg,len(t)); np.savez(SAL/f"m_{cap}_{tipo}_tsdf{paso*1000:g}.npz",v=v,t=t)
if set(que)=={"tsdf"}: raise SystemExit
g=np.load(D/"verdad.npz")["triangulos"].reshape(-1,3); lo,hi=g.min(0)-.15,g.max(0)+.15
X,N,C_,I,w=[],[],[],[],[]
for j,(z,M) in enumerate(zip(d,T)):
    h,ww=z.shape; e=W/ww; y,x=np.mgrid[0:h,0:ww]; r=np.stack([((x+.5)*e-k[2])/k[0],((y+.5)*e-k[3])/k[1],np.ones((h,ww))],-1)
    p=(r*z[...,None])@M[:3,:3].T+M[:3,3]
    s=max(1,round(.004*k[0]/e/np.median(z[z>0]))) ; gx=np.zeros_like(p); gy=np.zeros_like(p); gx[:,s:-s]=p[:,2*s:]-p[:,:-2*s]; gy[s:-s]=p[2*s:]-p[:-2*s]; n=np.cross(gy,gx); l=np.linalg.norm(n,axis=-1); n/=np.maximum(l,1e-12)[...,None]
    v=M[:3,3]-p; dist=np.linalg.norm(v,axis=-1); v/=np.maximum(dist,1e-9)[...,None]; co=(n*v).sum(-1); n[co<0]*=-1; co=np.abs(co)
    ok=(z>0)&(l>0)&(co>.15)&((p>lo)&(p<hi)).all(-1)
    salto=np.maximum(np.abs(gx).max(-1),np.abs(gy).max(-1)); ok&=salto<.03*s**.5+.02
    X.append(p[ok]); N.append(n[ok]); w.append(co[ok]*(1 if c is None else np.array([.03,.1,1.])[c[j][ok]])); I.append(np.full(ok.sum(),j)); im=np.asarray(Image.fromarray(ph[j]).resize((ww,h))); C_.append(im[ok])
X,N,w,I=map(np.concatenate,(X,N,w,I)); C_=np.concatenate(C_)
# una muestra por casilla y lado: media de posición y normal, y qué fotos la ven
q=np.floor((X-lo)/paso).astype(np.int64); lado=np.abs(N).argmax(1)*2+(N[np.arange(len(N)),np.abs(N).argmax(1)]>0); key=((q[:,0]*4096+q[:,1])*4096+q[:,2])*6+lado
_,inv=np.unique(key,return_inverse=True); m=inv.max()+1; sw=np.bincount(inv,w,m); mean=lambda A:np.stack([np.bincount(inv,w*A[:,i],m) for i in range(3)],1)/sw[:,None]
p,n,col=mean(X),mean(N),mean(C_.astype(float)); n/=np.linalg.norm(n,axis=1)[:,None]+1e-12
par=np.unique(inv.astype(np.int64)*64+I); vis_p,vis_i=par//64,par%64; cnt=np.bincount(vis_p,minlength=m); buenos=(cnt>=2)&(sw>.3)
NUBE="medidas"
if "nubetsdf" in que:
    NUBE="TSDF"; z_=np.load(SAL/f"m_{cap}_{tipo}_tsdf{'5' if tipo=='lidar' else '3'}.npz"); v_,t_=z_["v"].astype(float),z_["t"]; nn=np.cross(v_[t_[:,1]]-v_[t_[:,0]],v_[t_[:,2]]-v_[t_[:,0]]); vn=np.zeros_like(v_); [np.add.at(vn,t_[:,i],nn) for i in range(3)]; vn/=np.linalg.norm(vn,axis=1)[:,None]+1e-15
    u=((v_>lo)&(v_<hi)).all(1); v_,vn=v_[u],vn[u]; q=np.floor((v_-lo)/paso).astype(np.int64); lado=np.abs(vn).argmax(1)*2+(vn[np.arange(len(vn)),np.abs(vn).argmax(1)]>0); _,inv=np.unique(((q[:,0]*4096+q[:,1])*4096+q[:,2])*6+lado,return_inverse=True); m=inv.max()+1; cu=np.bincount(inv,minlength=m)
    mean=lambda A:np.stack([np.bincount(inv,A[:,i],m) for i in range(3)],1)/cu[:,None]; p,n=mean(v_),mean(vn); n/=np.linalg.norm(n,axis=1)[:,None]+1e-12; col=np.full((m,3),128.); a_,b_=[],[]
    for j,(z,M) in enumerate(zip(d,T)):
        h,ww=z.shape; e=W/ww; r=(p-M[:3,3])@M[:3,:3]; zz=np.maximum(r[:,2],1e-3); x=(r[:,0]/zz*k[0]+k[2])/e; y=(r[:,1]/zz*k[1]+k[3])/e; ok=(r[:,2]>.05)&(x>=0)&(y>=0)&(x<ww)&(y<h); x,y=[np.where(ok,c_,0).astype(int) for c_ in (x,y)]; dd=z[y,x]; vi=M[:3,3]-p; ok&=(dd>0)&(np.abs(dd-r[:,2])<(.015 if tipo=="lidar" else .005))&((vi*n).sum(1)>.1*np.linalg.norm(vi,axis=1)); i=np.flatnonzero(ok); a_.append(i); b_.append(np.full(len(i),j))
    vis_p,vis_i=np.concatenate(a_),np.concatenate(b_); o_=np.argsort(vis_p,kind="stable"); vis_p,vis_i=vis_p[o_],vis_i[o_]; cnt=np.bincount(vis_p,minlength=m); buenos=cnt>=2
print(cap,tipo,"puntos",m,buenos.sum(),flush=True); ini=np.r_[0,np.cumsum(cnt)]
idx=np.flatnonzero(buenos); p,n,col=p[idx],n[idx],col[idx]
W_=SAL/(f"w_{cap}_{tipo}_{NUBE}_{os.getpid()}"); shutil.rmtree(W_,ignore_errors=True); (W_/"sparse").mkdir(parents=True)
if "delaunay" in que or "poisson" in que:
    V=np.zeros(len(p),[(a_,"<f4") for a_ in ("x","y","z","nx","ny","nz")]+[(a_,"u1") for a_ in ("red","green","blue")])
    for i,a_ in enumerate("xyz"): V[a_]=p[:,i]; V["n"+a_]=n[:,i]; V[("red","green","blue")[i]]=col[:,i]
    head="ply\nformat binary_little_endian 1.0\nelement vertex %d\n"%len(p)+"".join(f"property {'float' if t[1]=='<f4' else 'uchar'} {t[0]}\n" for t in V.dtype.descr)+"end_header\n"
    (W_/"fused.ply").write_bytes(head.encode()+V.tobytes())
    with open(W_/"fused.ply.vis","wb") as f:
        f.write(struct.pack("<Q",len(p)))
        for i in idx: s=vis_i[ini[i]:ini[i+1]].astype("<u4"); f.write(struct.pack("<I",len(s))+s.tobytes())
    (W_/"sparse/cameras.txt").write_text(f"1 PINHOLE {W} {H} {k[0]} {k[1]} {k[2]} {k[3]}\n"); (W_/"sparse/points3D.txt").write_text("")
    s=""
    for j,M in enumerate(T):
        R=M[:3,:3].T; t=-R@M[:3,3]; qx=Rotation.from_matrix(R).as_quat(); s+=f"{j+1} {qx[3]} {qx[0]} {qx[1]} {qx[2]} {t[0]} {t[1]} {t[2]} 1 f{j:03}.png\n\n"
    (W_/"sparse/images.txt").write_text(s)
def mide_ply(f,nombre,seg):
    import trimesh; M=trimesh.load(f,process=False,force="mesh"); v,t=np.asarray(M.vertices,float),np.asarray(M.faces); fila(cap,tipo,nombre+" "+NUBE,mide(v,t),seg,len(t)); np.savez(SAL/f"m_{cap}_{tipo}_{nombre.split()[0]}_{NUBE}.npz",v=v,t=t)
if "delaunay" in que:
    for q_ in ["1"]:
        t0=time.time(); r=subprocess.run([B+"colmap","delaunay_mesher","--input_path",str(W_),"--input_type","dense","--output_path",str(W_/"d.ply"),"--DelaunayMeshing.quality_regularization",q_,"--DelaunayMeshing.max_proj_dist","0","--DelaunayMeshing.num_threads","4"],capture_output=True,text=True)
        if not (W_/"d.ply").exists(): print(r.stdout[-1500:],r.stderr[-1500:]); break
        mide_ply(W_/"d.ply",f"COLMAP q{q_} {paso*1000:g}mm",time.time()-t0)
if "poisson" in que:
    import open3d as o3
    pc=o3.geometry.PointCloud(o3.utility.Vector3dVector(p)); pc.normals=o3.utility.Vector3dVector(n)
    for pw in (4.,):
        t0=time.time(); M,den=o3.geometry.TriangleMesh.create_from_point_cloud_poisson(pc,width=paso*1.0); v=np.asarray(M.vertices); t=np.asarray(M.triangles)
        far=cKDTree(p).query(v,workers=-1)[0]>3*paso; t=t[~far[t].any(1)]; fila(cap,tipo,f"Poisson {paso*1000:g}mm {NUBE}",mide(v,t),time.time()-t0,len(t)); np.savez(SAL/f"m_{cap}_{tipo}_poisson_{NUBE}.npz",v=v,t=t)

if "openmvs" in que:
    (W_/"images").mkdir(); (W_/"stereo").mkdir(); [os.symlink(D.resolve()/f"foto_{j:03}.png",W_/f"images/f{j:03}.png") for j in range(len(T))]
    r=lambda *x: subprocess.run([B+x[0],*x[1:],"-w",str(W_.resolve()),"--max-threads","4"],capture_output=True,text=True); q=r("InterfaceCOLMAP","-i",".","-o","s.mvs","--image-folder","images")
    for nom,op in [("",[]),("-libre",["-f","1"])]:
        t0=time.time(); q=r("ReconstructMesh","-i","s.mvs","-p","s.ply","-o",f"o{nom}.ply","-d","0","--smooth","0" ,"--remove-spurious","0",*op); f=W_/f"o{nom}.ply"
        if f.exists(): mide_ply(f,f"OpenMVS{nom} {paso*1000:g}mm",time.time()-t0)
        else: print(q.stdout[-800:],q.stderr[-500:])
shutil.rmtree(W_)
