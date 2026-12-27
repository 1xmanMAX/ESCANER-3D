"""¿Pone el núcleo caras planas en los monitores de una sala vista en Espacio (4 m)? MuSHRoom, sala «computer» (CC BY 4.0).
  python sala_pantallas.py prepara <…/computer/iphone/long_capture> <captura> 161 201      después: ml/elementos/mascaras.py <captura>
  python sala_pantallas.py mira <captura> <libescaner_core.so>      → <captura>/c/caras.ply (la malla con las caras) y <captura>/caras.png: foto (verde, máscara; rojo, cara), malla, con caras, y además elementos"""
import json, sys, types
from pathlib import Path

import numpy as np
from PIL import Image

if sys.argv[1:2] == ["prepara"]:
    W,H=1008,756; D=Path(sys.argv[2]); fr={int(f["file_path"][-9:-4]):f for f in json.loads((D/"transformations.json").read_text())["frames"]}
    A=np.array([[1,0,0,0],[0,0,1,0],[0,-1,0,0],[0,0,0,1.]]); G=np.array([[0,-1,0,0],[1,0,0,0],[0,0,1,0],[0,0,0,1.]]); ve=[n for n in sorted(fr) if int(sys.argv[4])<=n<=int(sys.argv[5])]; S=Path(sys.argv[3]); S.mkdir(parents=True,exist_ok=True); T=[];L=[]
    k0=np.median([[fr[n]["fl_y"],fr[n]["fl_x"],fr[n]["cy"],738-fr[n]["cx"]] for n in ve],0)*W/994
    for i,n in enumerate(ve):
        g=fr[n]; k=np.array([g["fl_y"],g["fl_x"],g["cy"],738-g["cx"]]); sx,sy=k[0]/k0[0],k[1]/k0[1]; af=(sx,0,k[2]-k0[2]*sx,0,sy,k[3]-k0[3]*sy)
        Image.open(D/g["file_path"]).convert("RGB").transpose(Image.ROTATE_90).transform((W,H),Image.AFFINE,af,Image.BICUBIC).save(S/f"foto_{i:03}.png"); d=np.asarray(Image.open(D/g["depth_file_path"])).astype(np.float32)/1000; d=np.asarray(Image.fromarray(np.rot90(d).copy()).transform((W,H),Image.AFFINE,af,Image.NEAREST))
        L.append(d[((np.arange(192)+.5)*H/192).astype(int)][:,((np.arange(256)+.5)*W/256).astype(int)]); np.save(S/f"prof_{i:03}.npy",np.zeros((H,W),np.float32)); T.append(A@np.array(g["transform_matrix"])@np.diag([1,-1,-1,1.])@G)
    T=np.array(T); np.savez(S/"camaras.npz",cam_a_mundo=T,k=k0,tam=[W,H],arkit=T); np.savez(S/"lidar_real.npz",l=np.stack(L).astype(np.float32),c=np.full((len(L),192,256),2,np.uint8)); print(len(ve),'fotos',ve[0],ve[-1])
elif sys.argv[1:2] == ["mira"]:
    __file__ = str(Path(__file__).resolve().with_name("densa_pantallas.py")); exec(open(__file__).read().split("\nap = argparse")[0])
    a=types.SimpleNamespace(objeto=False); PESO,MOTAS,PLANO=.5,150,-1; L=core(sys.argv[3]); dib=dibujante(); D=Path(sys.argv[2]); S=D/'c'; S.mkdir(exist_ok=True)
    k,poses,_,fotos,ark,fu=carga(D,S,L); l,c=fu['LiDAR']; z=np.load(D/'elementos.npz'); base=S/'base'; shutil.rmtree(base,ignore_errors=True); dataset(base,fotos,k,ark); f=S/'l.ply'
    v0,t0,_=scan(L,list(zip(l,c,fotos,ark)),k,.008,f); q,n=caras_nucleo(L,base,f,z); pon_nucleo(L,f,q,n,S/'caras.ply'); vc,tc=ply(S/'caras.ply'); v,t,de,inf,_=corrige(L,base,S/'caras.ply',z)
    print('elementos:',[(i.clase,HECHO[i.estado],i.fotos if hasattr(i,'fotos') else '') for i in inf]); R=[(x.clase,np.array(x.centro),np.array(x.x),np.array(x.y),np.array(x.medio)) for x in q[:n]]; print(n,'caras:',[(r[0],[round(200*m) for m in r[4]]) for r in R])
    cuales=np.linspace(0,len(fotos)-1,5).round().astype(int); o=Image.new('RGB',(4*504,5*378)); s=lambda im:im.resize((504,378))
    def gris(x): return s(Image.fromarray(np.where(x>0,255*np.clip((4-x)/3.6,0,1),0).astype(np.uint8)).convert('RGB'))
    tapa=[]
    for h,i in enumerate(cuales):
        T=poses[i]; im=Image.fromarray(fotos[i]); d=ImageDraw.Draw(im); zd=dib(v0,t0,T,k,1008,756)
        for m_ in [m for g,cl,m in zip(z['foto'],z['clase'],z['mascara']) if g==i and cl in(72,73)]:
            m_=np.asarray(Image.fromarray(m_.astype(np.float32)).resize((1008,756),2))>0; b=m_^ndimage.binary_erosion(m_,iterations=3); y,x=np.nonzero(b); arr=np.asarray(im).copy(); arr[y,x]=(0,255,0); im=Image.fromarray(arr); d=ImageDraw.Draw(im)
        for r in R:
            P=np.array([r[1]+u*r[4][0]*r[2]+w*r[4][1]*r[3] for u,w in((-1,-1),(1,-1),(1,1),(-1,1))]); p=(P-T[:3,3])@T[:3,:3]
            if (p[:,2]>.15).all(): d.polygon([(k[0]*x/w+k[2],k[1]*y/w+k[3]) for x,y,w in p],outline=(255,0,0),width=4)
        for c_,x in enumerate((s(im),gris(zd),gris(dib(vc,tc,T,k,1008,756)),gris(dib(v,t,T,k,1008,756)))): o.paste(x,(504*c_,378*h))
    o.save(D/'caras.png')
    # cuántas pantallas vistas de frente tienen cara: por máscara, si una cara la cubre a >60 % IoU
    tot=ok=0; e=[]
    for i,cl,sc,m in zip(z['foto'],z['clase'],z['nota'],z['mascara']):
        if cl not in(72,73) or sc<.5: continue
        m=np.asarray(Image.fromarray(m.astype(np.float32)).resize((1008,756),2))>0; T=poses[i]
        if m.sum()<15000 or m[:4].any() or m[-4:].any() or m[:,:4].any() or m[:,-4:].any(): continue
        tot+=1; b=0
        for r in R:
            P=np.array([r[1]+u*r[4][0]*r[2]+w*r[4][1]*r[3] for u,w in((-1,-1),(1,-1),(1,1),(-1,1))]); p=(P-T[:3,3])@T[:3,:3]
            if (p[:,2]>.15).all(): im=Image.new('L',(1008,756)); ImageDraw.Draw(im).polygon([(k[0]*x/w+k[2],k[1]*y/w+k[3]) for x,y,w in p],fill=1); g=np.asarray(im)>0; b=max(b,(g&m).sum()/(g|m).sum())
        ok+=b>.6; e.append(round(b,2))
    print(f'{ok} de {tot} pantallas enteras y grandes con cara a IoU > 0,6',sorted(e))
else: print(__doc__)
