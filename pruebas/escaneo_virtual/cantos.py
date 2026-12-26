"""Lo que el error medio no ve: distancia a los cantos vivos y desvío de la dirección de la superficie; y el suelo del medidor.
  python cantos.py <captura> <malla.npz con v,t> …
La primera línea mide la malla real contra sí misma: por debajo de eso, ajuste.py no distingue."""
import sys
from pathlib import Path

AQUI = Path(__file__).resolve(); __file__ = str(AQUI.with_name("ajuste.py")); sys.path.insert(0, str(AQUI.parent))
exec(compile(AQUI.with_name("ajuste.py").read_text().split('\nif __name__ == "__main__"')[0], __file__, "exec"))
def pts(v,t,paso,r):
    e=np.cross(v[t[:,1]]-v[t[:,0]],v[t[:,2]]-v[t[:,0]]); ar=np.linalg.norm(e,axis=1); i=r.choice(len(t),int(min(ar.sum()/2/paso**2,3e6)),p=ar/ar.sum()); x,y=r.random((2,len(i),1)); f=x+y>1; x,y=np.where(f,1-x,x),np.where(f,1-y,y); return v[t[i,0]]+x*(v[t[i,1]]-v[t[i,0]])+y*(v[t[i,2]]-v[t[i,0]]),(e/np.maximum(ar,1e-15)[:,None])[i]
D=Path(sys.argv[1]); cap=D.name; z=np.load(D/"camaras.npz"); P,k=z["cam_a_mundo"],z["k"].astype(float); de=[np.load(D/f"prof_{i:03}.npy") for i in range(len(P))]; g=np.load(D/"verdad.npz")["triangulos"].astype(float); r=np.random.default_rng(3)
gv,gt=g.reshape(-1,3),np.arange(len(g)*3).reshape(-1,3); lo,hi=gv.min(0),gv.max(0); base=max(lo[1],0)+.012; p,n=pts(gv,gt,.0008,r); u=p[:,1]>base; p,n=p[u],n[u]; vis=seen(p,de,P,k,.003); p,n=p[vis],n[vis]
i=np.repeat(np.arange(len(g)),np.maximum(1,np.ceil(np.linalg.norm(np.cross(g[:,1]-g[:,0],g[:,2]-g[:,0]),axis=1)/8e-6)).astype(int).clip(max=4000)); x,y=r.random((2,len(i),1)); f=x+y>1; x,y=np.where(f,1-x,x),np.where(f,1-y,y); s=g[i,0]+x*(g[i,1]-g[i,0])+y*(g[i,2]-g[i,0]); ok=seen(s,de,P,k,.003); vis=np.bincount(i,ok if ok.dtype==bool else np.isin(np.arange(len(s)),ok),len(g))>0
m=medidor(D,de,P,k,.005)(g[vis].reshape(-1,3),np.arange(3*vis.sum()).reshape(-1,3)); print(f"{cap}: suelo del medidor {m['forma_medio']:.2f} mm (p95 {m['forma_p95']:.2f})",flush=True)
# aristas vivas: vecinos a <2 mm con normal a más de 50° y menos de 130°
T_=cKDTree(p); q=r.choice(len(p),min(60000,len(p)),replace=False); _,nb=T_.query(p[q],k=12,distance_upper_bound=.002,workers=-1); nb=np.where(nb==len(p),q[:,None],nb); co=np.einsum("ij,ikj->ik",n[q],n[nb]); canto=((co<.64)&(co>-.64)).sum(1)>=2; print(cap,"puntos en canto",canto.sum())
for f in sys.argv[2:]:
    m=np.load(f); v,t=m["v"].astype(float),m["t"]; c=v[t].mean(1); t=t[((c>lo-.03)&(c<hi+.03)).all(1)]; a_,b_=pts(v,t,.0012,r); M=cKDTree(a_); d,j=M.query(p[q],k=6,workers=-1)
    d0=d[:,0]; ca=np.einsum("ij,ikj->ik",n[q],b_[j]); ang=np.degrees(np.arccos(np.clip(ca.max(1),-1,1))); ce=d0<.01; l=~canto
    s=f"{Path(f).stem:34s} canto: a {1000*np.median(d0[canto]):.2f} mm, a <2 mm {100*(d0[canto]<.002).mean():.0f} % | normal: liso {np.median(ang[ce&l]):5.1f}° canto {np.median(ang[ce&canto]):5.1f}°"; print(s,flush=True)
