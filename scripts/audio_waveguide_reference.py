import argparse
import json
from pathlib import Path
import numpy as np
from scipy.io import wavfile
from scipy.signal import find_peaks, welch

# Offline, frozen-temperature plane-wave model. It is an alternative to the
# full CFD outlet signal; no serial application to that signal is performed.
RATE = 48000
GAMMA = 1.4
GAS_R = 287.05
P_AIR = 101325.0
T_AIR = 293.15
RHO_AIR = P_AIR / (GAS_R * T_AIR)
C_AIR = np.sqrt(GAMMA * GAS_R * T_AIR)

def area(diameter):
    return np.pi * diameter**2 / 4

def tube(f, length, diameter, temperature, loss=True):
    c = np.sqrt(GAMMA * GAS_R * temperature)
    rho = P_AIR / (GAS_R * temperature)
    z = rho*c/area(diameter)
    omega = 2*np.pi*f
    # Thermoviscous plane-wave approximation for a smooth circular duct.
    viscosity = 1.81e-5 * (temperature/T_AIR)**0.7
    alpha = np.sqrt(omega*viscosity/(2*rho)) * (1+(GAMMA-1)/np.sqrt(0.71))/(diameter/2*c) if loss else 0
    propagation = (alpha + 1j*(omega/c+alpha))*length
    diagonal = np.cosh(propagation)
    off = np.sinh(propagation)
    return (diagonal,z*off,off/z,diagonal)

def cascade(a,b):
    return (a[0]*b[0]+a[1]*b[2], a[0]*b[1]+a[1]*b[3],
            a[2]*b[0]+a[3]*b[2], a[2]*b[1]+a[3]*b[3])

def transfer(f, cfg, bank_cylinders, hot, cold, length_scale=1.0):
    runner = cfg.get("exhaust_runner_m",0.48)*length_scale
    runner_d = cfg.get("exhaust_diameter_m",0.039)
    tail = cfg.get("tail_length_m",1.24)*length_scale
    tail_d = cfg.get("tail_diameter_m",0.062)
    muffler_l = cfg.get("muffler_length_m",0.26)*length_scale
    muffler_d = cfg.get("muffler_diameter_m",0.108)
    side_l = cfg.get("resonator_length_m",0.14)*length_scale
    side_d = cfg.get("resonator_neck_diameter_m",0.024)
    volume = cfg.get("collector_m3",0.0011)
    omega = 2*np.pi*f
    c_hot = np.sqrt(GAMMA*GAS_R*hot)
    rho_hot = P_AIR/(GAS_R*hot)
    primary = tube(f,runner,runner_d,hot)
    side = tube(f,side_l,side_d,hot)
    tail_matrix = (np.ones_like(f,dtype=complex),np.zeros_like(f,dtype=complex),
                   np.zeros_like(f,dtype=complex),np.ones_like(f,dtype=complex))
    segments = max(8,int(np.ceil(tail/0.04)))
    for i in range(segments):
        fraction=(i+0.5)/segments
        x=2*(fraction-0.67)*tail
        section_area=area(tail_d)
        if abs(x)<muffler_l:
            section_area+=(area(muffler_d)-section_area)*(0.5+0.5*np.cos(np.pi*x/muffler_l))
        diameter=np.sqrt(4*section_area/np.pi)
        temperature=hot+(cold-hot)*fraction
        tail_matrix=cascade(tail_matrix,tube(f,tail/segments,diameter,temperature))
    c_cold=np.sqrt(GAMMA*GAS_R*cold)
    rho_cold=P_AIR/(GAS_R*cold)
    zc=rho_cold*c_cold/area(tail_d)
    tau=2*0.6133*(tail_d/2)/c_cold
    # Same low-frequency reflection form as the current CFD radiation boundary.
    reflection=-1/(1+1j*omega*tau)
    load=zc*(1+reflection)/(1-reflection)
    a,b,c,d=tail_matrix
    denom=a*load+b
    response=np.zeros_like(f,dtype=complex)
    active=f>0
    tail_admittance=(c[active]*load[active]+d[active])/denom[active]
    branch_admittance=side[2][active]/side[0][active]
    collector=1j*omega[active]*volume/(rho_hot*c_hot*c_hot)
    # Each imposed valve source U_in and collector-end pressure p obey
    # U_collector=(U_in - T21*p)/T22. Flow balance at collector gives p.
    response[active]=1/(primary[3][active]*(tail_admittance+branch_admittance+collector)
                        +bank_cylinders*primary[2][active])/denom[active]
    response[0]=1.0
    return response

def band_metrics(x):
    f,p=welch(x,RATE,nperseg=12000)
    total=p.sum()
    return {f"{lo}-{hi}":float(10*np.log10(max(p[(f>=lo)&(f<hi)].sum()/total,1e-30)))
            for lo,hi in [(20,100),(100,250),(420,445),(1000,4000),(4000,8000)]}

def simple_tube_check():
    f=np.linspace(20,250,23001)
    # Pressure-release tube driven by specified input volume flow, lossless.
    for length in (1.0,1.2):
        effective=length+0.6133*0.0355
        target=C_AIR/(4*effective)
        response=1/np.abs(tube(f,effective,0.071,T_AIR,loss=False)[3])
        peak=f[find_peaks(response)[0][0]]
        assert abs(peak/target-1)<0.0002,(peak,target)
        print("quarter wave",length,round(peak,3),round(target,3))

def run(root,config_path):
    cfg=json.loads(config_path.read_text())
    if cfg.get("exhaust_crossover", 0) != 0 or sorted(cfg["banks"]) != [0]*4 + [1]*4:
        raise ValueError("This first offline model uses the V8 independent-bank recording and listener layout")
    simple_tube_check()
    report={}
    for name in ("warm-idle","hold4000"):
        data=np.genfromtxt(root/"extra"/name/"acoustic.csv",delimiter=",",names=True)
        old=np.genfromtxt(root/"monopole4500"/("v8-"+name)/"trace.csv",delimiter=",",names=True)
        end=data["time_s"][-1]
        begin=end-2
        t=np.arange(begin,end,1/RATE)
        n=len(t)
        fft_n=1<<int(np.ceil(np.log2(n+RATE)))
        f=np.fft.rfftfreq(fft_n,1/RATE)
        omega=2*np.pi*f
        hot=float(np.median(old["collector_k"][old["time_s"]>=end-1]))
        banks=np.array(cfg["banks"])
        signal=np.zeros((n,2))
        info={}
        for bank in sorted(set(banks)):
            cold=float(np.median(data[f"outlet{bank}_k"][data["time_s"]>=end-1]))
            density=P_AIR/(GAS_R*hot)
            flow=sum(np.interp(t,data["time_s"],data[f"exhaust{i}_kg_s"]) for i in np.flatnonzero(banks==bank))/density
            flow-=np.mean(flow)
            fade=min(RATE//20,n//2)
            flow[:fade]*=np.linspace(0,1,fade)
            flow[-fade:]*=np.linspace(1,0,fade)
            source=np.fft.rfft(flow,n=fft_n)
            h=transfer(f,cfg,int(np.sum(banks==bank)),hot,cold)
            long=transfer(f,cfg,int(np.sum(banks==bank)),hot,cold,1.2)
            # Limit prototype to planar propagation below 90% of first transverse cut-off.
            cut=0.9*1.841*np.sqrt(GAMMA*GAS_R*min(hot,cold))/(np.pi*cfg.get("tail_diameter_m",0.062))
            taper=np.clip((cut-f)/(0.2*cut),0,1)
            radiated=source*h*(1j*omega)*taper
            xbank=(-0.42,0.42)[bank]
            for ear,xear in enumerate((-0.0875,0.0875)):
                r=np.sqrt(1.65**2+(xear-xbank)**2+(1.18-0.29)**2)
                g=np.sqrt(1.65**2+(xear-xbank)**2+(1.18+0.29)**2)
                field=RHO_AIR/(4*np.pi)*(np.exp(-1j*omega*r/C_AIR)/r+0.23*np.exp(-1j*omega*g/C_AIR)/g)
                signal[:,ear]+=np.fft.irfft(radiated*field,n=fft_n)[:n]
            def peaks(resp):
                ids=find_peaks(abs(resp))[0]
                ids=ids[(f[ids]>30)&(f[ids]<cut)]
                return sorted([float(f[j]) for j in ids[np.argsort(abs(resp[ids]))[-5:]]])
            info[str(bank)]={"collector_temperature_k":hot,"outlet_temperature_k":cold,
                             "cutoff_hz":float(cut),"flow_band_energy_db":band_metrics(flow[-RATE:]),
                             "dominant_network_peaks_hz":peaks(h),"longer_network_peaks_hz":peaks(long)}
        assert np.isfinite(signal).all()
        dest=root/"waveguide-offline"
        dest.mkdir(exist_ok=True)
        # Keep Pa in float WAV for diagnostics, write separately normalized listening clip.
        wavfile.write(dest/(name+"-pressure.wav"),RATE,signal.astype(np.float32))
        a=wavfile.read(root/"standard"/("v8-"+name)/"final.wav")[1][-RATE:]
        b=signal[-RATE:]
        rms=lambda v:np.sqrt(np.mean(v*v))
        a=a/rms(a); b=b/rms(b)
        gain=0.85/max(abs(a).max(),abs(b).max())
        wavfile.write(dest/(name+"-A-standard.wav"),RATE,np.rint(a*gain*32767).astype(np.int16))
        wavfile.write(dest/(name+"-B-waveguide.wav"),RATE,np.rint(b*gain*32767).astype(np.int16))
        report[name]={"banks":info,"pressure_band_energy_db":band_metrics(signal[-RATE:].mean(1))}
        print(name,report[name])
    (root/"waveguide-offline"/"report.json").write_text(json.dumps(report,indent=2),encoding="utf-8")

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--root",type=Path,default=Path("captures/audio-physical-step6"))
    parser.add_argument("--config",type=Path,default=Path("configs/v8.json"))
    args=parser.parse_args()
    run(args.root,args.config)
