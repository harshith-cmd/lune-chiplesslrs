"""Whole link against a simulated transmitter: python3 test_link.py. Needs numpy and gcc.

The loops below repeat rover_find and rover_follow of rover.h, with the timing expected on the chip."""
import sys; sys.dont_write_bytecode=True
from sim import *
class Tx:
    def __init__(s,l,uid,ppm,cfo,den,mirrored,snr,rng):
        s.seq=[l.t_seq(i) for i in range(240)]; s.uid=uid; s.per=4000*(1+ppm*1e-6); s.cfo=cfo; s.den=den; s.m=mirrored; s.snr=snr; s.rng=rng
        s.phase=rng.uniform(0,4000); s.n0=int(rng.integers(0,960)); s.off=set(); s.dead=(1e18,1e18); s.sticks=(1500,1500)
    def data(s,n):
        N=n+s.n0; nonce=N&255; idx=N//4%240
        if nonce%s.den==0 and s.den>1: return None,idx
        if s.seq[idx]==41 and N%4==1 and (N//320)%4==0: d=[2,idx,nonce,7<<1&14,s.uid[1],s.uid[2],0,0]; slot=0
        else:
            v=[int(round((u-988)*1023/1024)) for u in (s.sticks[0],s.sticks[1],988,1500)]; b=sum(x<<10*i for i,x in enumerate(v))
            d=[0]+[b>>8*i&255 for i in range(5)]+[0x80|N&63,0]; slot=N%4+1
        c=crc(d,s.uid,slot); d[7]=c&255; d[0]|=(c>>8)<<2; return d,idx
    def air(s,start,ch,pairs=30700):
        """What a capture from `start` us on a channel holds."""
        dat=None; k=int((start-s.phase)//s.per)
        x=np.zeros(pairs,complex); t0=start-s.phase
        for n in (k,k+1):
            on=n*s.per; d,idx=s.data(n)
            if d and s.seq[idx]==ch and not s.dead[0]<start<s.dead[1]:
                x+=packet((t0-on)*1e-6+np.arange(pairs)/FS,d)
        n=np.arange(pairs)/FS+start*1e-6%1
        x=x*np.exp(2j*np.pi*s.cfo*n)
        if s.m: x=np.conj(x)
        amp=60; x=x*np.exp(2j*np.pi*4e6*n)*amp; g=amp/10**(s.snr/20)*np.sqrt(FS/BW/2)
        x+=g*(s.rng.normal(size=pairs)+1j*s.rng.normal(size=pairs)); x*=min(1,150/np.sqrt(np.mean(abs(x)**2)))
        i=np.clip(np.rint(x.real+9),-512,511).astype(int); q=np.clip(np.rint(-x.imag-14),-512,511).astype(int); sp=15812
        w=((i&1023)|((q&1023)<<10)).astype(np.uint32); ram=np.zeros(32768,np.uint32); ram[:sp]=w[:sp]; ram[16384+sp:]=w[sp:16384]; ram[16384:pairs]=w[16384:]
        return ram,sp,pairs
def run(l,tx,seconds,decode=5600,log=None):
    now=1000.; phase=None; phase_at=0; heard=None; first=None; asked=got=0; lost=0; bad=0; stats=[]; P=832000
    while now<seconds*1e6:
        # rover_find
        if heard is None:
            when=now+100
            if phase is not None and now-phase_at>5e6: phase=None
            if phase is not None:
                aim=phase+620*208; soon=int((now+350)*208); when=(aim+((soon-aim+P-1)//P if soon>aim else 0)*P)//208
            st=int(when); cp=tx.air(st+tx.rng.uniform(0,1),41); now=st+1950
            for m in (False,True):
                ok,p=search(l,cp,m); now+=4100
                if ok:
                    phase=st*208+p.start; phase_at=st
                    if not p.failed and l.t_begin(ctypes.byref(p),phase,m): heard=st; first=first or st
                    break
            tuned=41; continue
        # rover_follow
        if now-heard>(1.5e6 if l.t_settled() else 4e5): heard=None; phase=None; lost+=1; continue
        lead=1425*208; n=l.t_next(int((now+60)*208)-lead)
        if l.t_channel(n)!=tuned: n=l.t_next(int((now+410)*208)-lead); tuned=l.t_channel(n)
        st=(l.t_time(n)+lead)//208; assert st>=now-1; cp=tx.air(st+tx.rng.uniform(0,1),tuned); now=st+1950
        ok,p=track(l,cp,l.t_time(n)-st*208,tx.found_m if hasattr(tx,'found_m') else tx.m); asked+=1
        tuned=l.t_channel(l.t_next(int((now+decode)*208)-lead)); now+=decode
        if ok and l.t_valid(n,ctypes.byref(p)):
            got+=1; heard=st; l.t_heard(n,st*208+p.start); stats.append(st)
            if p.data[0]&3==0 and l.t_settled():
                bad+=abs(l.t_stick(p.data,0)-tx.sticks[0])>2 or abs(l.t_stick(p.data,1)-tx.sticks[1])>2
        else: l.t_missed()
    return first,asked,got,lost,bad,stats
l=lib(); rng=np.random.default_rng(int(sys.argv[1]) if len(sys.argv)>1 else 5); fails=0
print('uid parity  ratio   ppm    cfo kHz  SNR | found after  received/asked  per second  lost  wrong sticks')
for k,(den,snr,dec) in enumerate([(2,10,5600),(64,10,5600),(2,0,5600),(64,0,5600),(1,-3,5600),(2,10,6900),(128,10,6900),(2,-2,5600)]):
    uid=[int(x) for x in rng.integers(0,256,4)]; uid[3]=uid[3]&254|k&1
    l.t_uid((ctypes.c_uint8*4)(*uid)); tx=Tx(l,uid,rng.uniform(-30,30),rng.uniform(-45e3,45e3),den,bool(k&1),snr,rng); tx.sticks=(1200,1900)
    f,a,g,lo,b,st=run(l,tx,12,dec); T=(12e6-f)/1e6 if f else 1
    print('%6d  1:%-5d %5.1f  %7.1f  %4d | %8.1f s  %6d/%-6d  %8.0f  %5d  %5d'%(uid[3]&1,den,(tx.per/4000-1)*1e6,tx.cfo/1e3,snr,(f or 0)/1e6,g,a,g/T,lo,b)); fails+=b>0 or not f
# signal loss
uid=[1,2,3,4]; l.t_uid((ctypes.c_uint8*4)(*uid)); tx=Tx(l,uid,20,2e4,64,False,10,rng); tx.dead=(7e6,8e6); r=run(l,tx,10)
gap=[b for a,b in zip(r[5],r[5][1:]) if b-a>5e5]; print('1 s loss at 7.0 s: resumed at',[round(x/1e6,3) for x in gap],'searches again:',r[3])
tx=Tx(l,uid,20,2e4,64,False,10,rng); tx.dead=(6e6,9e6); r=run(l,tx,16); gap=[b for a,b in zip(r[5],r[5][1:]) if b-a>5e5]; print('3 s loss at 6.0 s: resumed at',[round(x/1e6,2) for x in gap],'searches again:',r[3])
o=(ctypes.c_int*2)()
for s,d,w in ((1500,1500,(0,0)),(1500,2012,(1000,1000)),(1500,988,(-1000,-1000)),(2012,1500,(1000,-1000)),(2012,2012,(1000,0)),(1520,1490,(0,0))):
    l.t_mix(s,d,o); fails+=tuple(o)!=w
print('FAILED' if fails else 'ok'); sys.exit(fails>0)
