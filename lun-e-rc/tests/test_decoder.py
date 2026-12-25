"""Packet decoder against simulated captures, next to the ESP32-S3 decoder: python3 test_decoder.py [packets]"""
import sys; sys.dont_write_bytecode=True
from sim import *
subprocess.run(['gcc','-O2','-shared','-fPIC',H+'/../../esp-sdr-main/main/targets/esp32s3/lora_rx.c','-lm','-o','/tmp/s3_decoder.so'],check=True)
ref=ctypes.CDLL('/tmp/s3_decoder.so'); ref.lora_rx_scratch.restype=ctypes.c_uint32
ref.lora_rx_decode.argtypes=[ctypes.c_void_p,ctypes.c_uint32,ctypes.c_uint,ctypes.c_void_p,ctypes.c_uint,ctypes.c_void_p]
class RP(ctypes.Structure): _fields_=[('start',ctypes.c_int32),('data',ctypes.c_uint8*8),('symbols',ctypes.c_uint8),('fixed',ctypes.c_uint8),('failed',ctypes.c_uint8),('cfo',ctypes.c_int16),('level',ctypes.c_uint16)]
rng=np.random.default_rng(1); scr=np.zeros(ref.lora_rx_scratch(6)+64,np.uint8); a=(scr.ctypes.data+15)&~15
for m in (False,True):
    good=0
    for k in range(50):
        d=list(rng.integers(0,256,8)); t=np.arange(-600,8000)/2e6; x=30*packet(t,d); x=np.conj(x) if m else x; x=x+rng.normal(size=len(t))*2
        iq=np.empty(2*len(t),np.int8); iq[::2]=x.real; iq[1::2]=-x.imag; o=(RP*4)()
        n=ref.lora_rx_decode(iq.ctypes.data,len(t),6,o,4,a); good+=n==1 and list(o[0].data)==d
    print('ESP32-S3 decoder, %s IQ: %d/50'%('inverted' if m else 'standard',good))
l=lib(); N=int(sys.argv[1]) if len(sys.argv)>1 else 100; fails=0
print('SNR dB  following %  finding %')
for snr in (10,0,-3,-5,-6,-8):
    g=s=0
    for k in range(N):
        d=[int(x) for x in rng.integers(0,256,8)]; m=bool(k&1); cfo=rng.uniform(-6e4,6e4)
        cp=capture(d,1420+rng.uniform(-15,15),snr,cfo,m,rng=rng); ok,p=track(l,cp,-1420*208,m); g+=ok and list(p.data)==d
        cp=capture(d,rng.uniform(560,690),snr,cfo,m,rng=rng); ok,p=search(l,cp,m); s+=ok and not p.failed and list(p.data)==d
    print('%5d   %9.0f  %9.0f'%(snr,100*g/N,100*s/N)); fails+=snr>=0 and g<N*.98
sys.exit(fails>0)
