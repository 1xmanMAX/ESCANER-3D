"""Capas dobles y ruido de una malla, sin necesidad de referencia: python capas.py a.ply b.ply …
Capa doble: a menos de 3 cm en planta y entre 1,5 y 15 cm por delante o por detrás hay otra superficie que mira al mismo lado."""
import sys,numpy as np;from scipy.spatial import cKDTree
def ply(f):
    b=open(f,'rb').read();i=b.index(b'end_header\n')+11;h=b[:i].decode().split('\n');nv=int([l for l in h if 'element vertex' in l][0].split()[2]);nf=int([l for l in h if 'element face' in l][0].split()[2]);t={'float':'f4','uchar':'u1','int':'i4','uint':'u4'};dt=[];
    for l in h[h.index([l for l in h if 'element vertex' in l][0])+1:]:
        if l.startswith('property') and 'list' not in l: dt.append((l.split()[2],'<'+t[l.split()[1]]))
        else: break
    v=np.frombuffer(b,np.dtype(dt),nv,i);j=i+nv*v.dtype.itemsize;f=np.frombuffer(b,np.dtype([('n','u1'),('i','<i4',3)]),nf,j);return np.stack([v['x'],v['y'],v['z']],1).astype(float),f['i']
for f in sys.argv[1:]:
    v,t=ply(f);a,b,c=v[t[:,0]],v[t[:,1]],v[t[:,2]];n=np.cross(b-a,c-a);A=np.linalg.norm(n,axis=1)/2;ok=A>0;n=n[ok]/(2*A[ok,None]);C=((a+b+c)/3)[ok];A=A[ok];r=np.random.default_rng(0)
    N=int(A.sum()/.0002);k=r.choice(len(A),N,p=A/A.sum());P,Q=C[k],n[k];T=cKDTree(P);q=r.choice(N,6000,replace=False);d=0
    for i in q:
        j=np.array(T.query_ball_point(P[i],.15));w=P[j]-P[i];h=w@Q[i];l=np.linalg.norm(w-h[:,None]*Q[i],axis=1);d+=((np.abs(h)>.015)&(l<.03)&(Q[j]@Q[i]>.8)).sum()>=3
    # ruido: cuánto se aparta cada punto del plano de sus vecinos a 5 cm
    e=[];[e.append(np.sqrt(max(np.linalg.eigvalsh(np.cov(P[T.query_ball_point(P[i],.05)].T))[0],0))) for i in q[:2000] if len(T.query_ball_point(P[i],.05))>12]
    print(f"{f.split('/')[-1]:28s} {A.sum():6.1f} m²  con otra capa a 1,5–15 cm: {100*d/len(q):4.1f} %  rugosidad {1000*np.median(e):.1f} mm (p90 {1000*np.percentile(e,90):.1f})")
