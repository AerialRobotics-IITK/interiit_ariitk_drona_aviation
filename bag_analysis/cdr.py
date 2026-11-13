import struct
class R:
    def __init__(s,b): s.b=b; s.o=4
    def al(s,n): s.o=4+((s.o-4+n-1)//n)*n
    def u8(s): v=s.b[s.o]; s.o+=1; return v
    def i32(s): s.al(4); v=struct.unpack_from('<i',s.b,s.o)[0]; s.o+=4; return v
    def u32(s): s.al(4); v=struct.unpack_from('<I',s.b,s.o)[0]; s.o+=4; return v
    def f32(s): s.al(4); v=struct.unpack_from('<f',s.b,s.o)[0]; s.o+=4; return v
    def f64(s): s.al(8); v=struct.unpack_from('<d',s.b,s.o)[0]; s.o+=8; return v
    def f64n(s,n): s.al(8); v=struct.unpack_from('<%dd'%n,s.b,s.o); s.o+=8*n; return v
    def st(s):
        n=s.u32(); v=s.b[s.o:s.o+n-1].decode(errors='replace'); s.o+=n; return v
    def hdr(s): return s.i32()+s.u32()*1e-9, s.st()
def odom(b):
    r=R(b); t,fid=r.hdr(); cf=r.st(); p=r.f64n(7); pc=r.f64n(36); tw=r.f64n(6); tc=r.f64n(36)
    return dict(t=t,x=p[0],y=p[1],z=p[2],qx=p[3],qy=p[4],qz=p[5],qw=p[6],vx=tw[0],vy=tw[1],vz=tw[2],wx=tw[3],wy=tw[4],wz=tw[5],
      cxx=pc[0],cyy=pc[7],czz=pc[14],cyawyaw=pc[35],cvxx=tc[0],cvyy=tc[7])
def markers(b):
    r=R(b); t,_=r.hdr(); ci=r.u8(); k=r.f64n(4); ex=r.f32(); n=r.u32(); ms=[]
    for _ in range(n):
        i=r.i32(); c=r.f64n(8); ms.append((i,c))
    return t,ci,k,ex,ms
def diag(b):
    r=R(b); t,_=r.hdr(); n=r.u32(); out=[]
    for _ in range(n):
        lvl=r.u8(); name=r.st(); msg=r.st(); hw=r.st(); m=r.u32(); kv={}
        for _ in range(m): k=r.st(); v=r.st(); kv[k]=v
        out.append((lvl,name,msg,kv))
    return t,out
