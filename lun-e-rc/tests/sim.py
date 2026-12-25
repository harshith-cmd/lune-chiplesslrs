"""Independent ELRS 250 Hz modulator producing raw C3 captures, and a Monte Carlo of the decoder."""
import ctypes, numpy as np, subprocess, sys, os
H=os.path.dirname(os.path.abspath(__file__)); FS=16e6; BW=812500.; T=64/BW
WH=[0xff,0xfe,0xfc,0xf8,0xf0,0xe1,0xc2,0x85]
def symbols(data):
    d=[a^b for a,b in zip(data,WH)]; nib=[]
    for b in d: nib+=[b&15,b>>4]
    cw=[]
    for n in nib:
        b=[n>>i&1 for i in range(4)]
        cw.append(b+[b[0]^b[1]^b[2],b[1]^b[2]^b[3],b[0]^b[1]^b[3],b[0]^b[2]^b[3]])
    bits=[cw[k][j] for j in range(8) for k in range(16)]+[0]*4
    out=[]
    for i in range(22):
        g=sum(bits[6*i+b]<<b for b in range(6)); v=0
        while g: v^=g; g>>=1
        out.append((v+1)%64)
    return out
def phase(t,k,down=False):
    # continuous frequency chirp from -BW/2 + k*BW/64, wrapping at +BW/2
    f0=k*BW/64; mu=BW/T; tw=(BW-f0)/mu
    ph=2*np.pi*((f0-BW/2)*t+mu*t*t/2)-np.where(t>=tw,2*np.pi*BW*(t-tw),0)
    return -ph if down else ph
def crc(data,uid,slot):
    c=((uid[2]<<8)|uid[3])^3
    for i in range(7):
        c^=((data[i] if i else (data[0]&3)|slot<<2))<<6
        for _ in range(8): c=(c<<1^0x2e57) if c&0x2000 else c<<1
        c&=0x3fff
    return c
def packet(t,data):
    """Complex baseband at times t from the packet start."""
    seq=[(0,0,1)]*14+[(8,0,1),(16,0,1),(0,1,1),(0,1,1),(0,1,.25),(0,0,1),(0,0,1)]+[(s,0,1) for s in symbols(data)]
    out=np.zeros(len(t),complex); at=0
    for k,dn,l in seq:
        a,b=np.searchsorted(t,[at,at+l*T-1e-12]); out[a:b]=np.exp(1j*phase(t[a:b]-at,k,dn)); at+=l*T
    return out
def capture(data,start_us,snr_db,cfo=0,mirrored=False,amp=60,pairs=30700,dc=(9,-14),split=15812,rng=None,wifi=0):
    """snr in the 812.5 kHz channel. start_us: capture start after the packet start."""
    rng=rng or np.random.default_rng(0)
    n=np.arange(pairs); t=start_us*1e-6+n/FS
    s=packet(t,data)*np.exp(2j*np.pi*cfo*t)
    if mirrored: s=np.conj(s)
    s=s*np.exp(2j*np.pi*4e6*t)*amp
    sig=amp/10**(snr_db/20)*np.sqrt(FS/BW/2)
    x=s+sig*(rng.normal(size=pairs)+1j*rng.normal(size=pairs))
    scale=min(1,150/np.sqrt(np.mean(abs(x)**2))); x*=scale     # AGC
    i=np.clip(np.rint(x.real+dc[0]),-512,511).astype(int); q=np.clip(np.rint(-x.imag+dc[1]),-512,511).astype(int)
    w=((i&1023)|((q&1023)<<10)|(rng.integers(0,4096,pairs)<<20)).astype(np.uint32)
    ram=np.full(32768,0xa5c33c5a,np.uint32); ram[:split]=w[:split]; ram[16384+split:32768]=w[split:16384]; ram[16384:16384+pairs-16384]=w[16384:]
    return ram,split,pairs
class Cap(ctypes.Structure): _fields_=[('ram',ctypes.c_void_p),('split',ctypes.c_uint32),('pairs',ctypes.c_uint32)]
class Pkt(ctypes.Structure): _fields_=[('start',ctypes.c_int32),('data',ctypes.c_uint8*8),('symbols',ctypes.c_uint8),('fixed',ctypes.c_uint8),('failed',ctypes.c_uint8)]
SOURCE=H+'/../../esp-sdr-main/main/targets/esp32c3'
def lib():
    import tempfile
    so=tempfile.mkdtemp()+'/link.so'
    subprocess.run(['gcc','-O2','-Wall','-Wextra','-shared','-fPIC','-I'+SOURCE,H+'/link_shim.c','-o',so],check=True)
    l=ctypes.CDLL(so); P=ctypes.c_void_p; B=ctypes.c_bool; I=ctypes.c_int64; U=ctypes.c_uint32
    for n,r,a in (('c3l_track',B,[P,ctypes.c_int32,B,P]),('c3l_search',B,[P,B,P]),('t_begin',B,[P,I,B]),('t_next',U,[I]),('t_time',I,[U]),('t_valid',B,[U,P]),('t_heard',None,[U,I]),('t_settled',B,[]),('t_channel',ctypes.c_int,[U])):
        f=getattr(l,n); f.restype=r; f.argtypes=a
    return l
def track(l,cp,exp,m):
    c=Cap(cp[0].ctypes.data,cp[1],cp[2]); p=Pkt(); ok=l.c3l_track(ctypes.byref(c),int(exp),m,ctypes.byref(p)); return ok,p
def search(l,cp,m):
    c=Cap(cp[0].ctypes.data,cp[1],cp[2]); p=Pkt(); ok=l.c3l_search(ctypes.byref(c),m,ctypes.byref(p)); return ok,p
