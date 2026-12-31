"""Compare steady-state sampling groups without changing the controller."""
import csv
import json
import math
from pathlib import Path
import struct
import sys
from collections import defaultdict

import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(OUT.parents[2] / "scope_tools"))
from capture_justfloat import decode_frames
NOISE = struct.Struct("<H3H5h4H")
ROTOR = struct.Struct("<HH6hHHI")
FAST = struct.Struct("<hh6H")
loaded = defaultdict(list)
phase = ["ia_mA","ib_mA","ic_mA"]
dq = ["id_mA","iq_mA"]
raw_names = ["adc_a","adc_b","adc_c"]

def add(group, trial, fs, values, target):
    for name in phase + dq:
        if name in values:
            values[name] = np.asarray(values[name], dtype=float)
    if all(name in values for name in phase):
        values["sum_abc_mA"] = sum(values[name] for name in phase)
    loaded[group].append((trial, fs, values, target))

for path in sorted(OUT.glob("N01_*.csv")):
    rows = np.genfromtxt(path,delimiter=",",names=True)
    t = rows["host_s"]
    if len(t) < 200 or np.any(np.diff(t) > 0.060):
        raise ValueError(f"Insufficient bus-off cadence: {path}")
    fs = (len(t)-1)/(t[-1]-t[0])
    i = (len(t)-200)//2
    add("N01",int(path.stem[-1]),fs,{name:rows[name][i:i+200] for name in rows.dtype.names},0)

def columns(rows, names):
    data = np.array(rows).T
    return dict(zip(names,data))

for entry in (OUT/"bench_runs.tsv").read_text(encoding="utf-8").splitlines():
    test,trial,folder = entry.split("\t",2)
    folder = Path(folder)
    trial = int(trial)
    run = json.loads((folder/"summary.json").read_text(encoding="utf-8"))
    frames = []
    decode_frames(bytearray((folder/"com8.bin").read_bytes()),frames,False)
    uart_channels = [0,1,2,12,13,14,15,21,26,30,31,32,43,55]
    uart_data = [[i,*(frame["values"][source] for source in uart_channels)]
                 for i,frame in enumerate(frames) if frame["channel_count"]==62]
    np.savetxt(OUT/f"{test}_{trial}_uart.csv",uart_data,delimiter=",",comments="",
               header="frame,"+",".join(f"ch{c}" for c in uart_channels),fmt="%.9g")
    theta = run["initial_electrical_angle_rad"]
    if test != "D-step":
        rows = list(NOISE.iter_unpack((folder/"trace.bin").read_bytes()))
        cols = columns([r for r in rows if 155<=r[0]<195],
                       ["ms",*raw_names,*phase,*dq,"duty_a_bp","duty_b_bp","duty_c_bp","flags"])
        if test != "noise-A":
            a,b,c = (cols[f"duty_{letter}_bp"]/10000 for letter in "abc")
            bus = run["initial_bus_V"]
            va = (2*a-b-c)*bus/3
            vb = (b-c)*bus/np.sqrt(3)
            cols["ud_est_mV"] = (va*np.cos(theta)+vb*np.sin(theta))*1000
            cols["uq_est_mV"] = (vb*np.cos(theta)-va*np.sin(theta))*1000
        add({"noise-A":"N02","noise-B":"N03","noise-C":"N04_250"}[test],trial,1000,cols,
            {"noise-A":0,"noise-B":0,"noise-C":250}[test])
        continue
    rows = list(ROTOR.iter_unpack((folder/"trace.bin").read_bytes()))
    for group,lo in (("N04_100",55),("N04_500",155)):
        cols = columns([r for r in rows if lo<=r[0]<lo+40],
                       ["ms","encoder_count","speed_mrad_s","id_ref_mA",*dq,
                        "ud_mV","uq_mV","bus_mV","execution_cycles","commits"])
        target = 100 if lo==55 else 500
        assert np.all(cols["id_ref_mA"]==target)
        cols["angle_est_rad"] = (theta+(cols["encoder_count"]-run["initial_encoder_count"])
                                 *2*np.pi*14/16384)%(2*np.pi)
        add(group,trial,1000,cols,target)
    timing = json.loads((folder/"fast_timing.json").read_text(encoding="utf-8"))
    rows = list(FAST.iter_unpack((folder/"fast_trace.bin").read_bytes()))
    cols = columns(rows[550:950],[*dq,*raw_names,"limit_flags","execution_cycles","margin_ticks"])
    for name,adc,zero in zip(phase,raw_names,timing["zero_counts"]):
        cols[name] = (zero-cols[adc])*33000/4096
    add("N04_500_fast",trial,10000,cols,500)

stats = []
correlations = []
spectra = {}
def describe(group,trial,rate,name,method,x,target):
    return dict(group=group,trial=trial,sample_rate_Hz=rate,channel=name,window=method,
                samples=len(x),mean=float(np.mean(x)),std=float(np.std(x)),
                pp=float(np.ptp(x)),min=float(np.min(x)),max=float(np.max(x)),
                target_error=float(np.mean(x)-target) if name in dq else "",
                in_band_pct=float(np.mean(np.abs(x-target)<=20)*100) if name=="id_mA" else "",
                raw_window_all_within_20mA=bool(np.all(np.abs(x-target)<=20))
                if name=="id_mA" and method=="raw" else "")
for group,captures in loaded.items():
    psd = []
    for trial,fs,channels,target in captures:
        names = list(channels)
        data = np.column_stack([channels[name] for name in names])
        np.savetxt(OUT/f"{group}_{trial}_window.csv",data,delimiter=",",header=",".join(names),
                   comments="",fmt="%.9g")
        for name in names:
            if name in ("ms","host_s","flags","commits","limit_flags"):
                continue
            x = np.asarray(channels[name])
            ref = target if name=="id_mA" else 0
            stats.append(describe(group,trial,fs,name,"raw",x,ref))
            for ms in (1,5,10):
                if fs>=1000 and name in phase+dq+["sum_abc_mA"]:
                    block = round(fs*ms/1000)
                    avg = x[:len(x)//block*block].reshape(-1,block).mean(1)
                    stats.append(describe(group,trial,fs,name,f"{ms}ms",avg,ref))
        corr_names = [n for n in phase+dq+["sum_abc_mA","bus_mV","bus_V","ud_mV","uq_mV",
                                           "ud_est_mV","uq_est_mV","duty_a_bp","duty_b_bp",
                                           "duty_c_bp","angle_rad","angle_est_rad"] if n in channels]
        for i,name in enumerate(corr_names):
            x = np.asarray(channels[name])
            for other in corr_names[i+1:]:
                y = np.asarray(channels[other])
                if np.std(x)>0 and np.std(y)>0:
                    correlations.append(dict(group=group,trial=trial,x=name,y=other,
                                             pearson_r=float(np.corrcoef(x,y)[0,1])))
        x = np.asarray(channels["id_mA"])
        w = np.hanning(len(x))
        spectrum = np.fft.rfft(w*(x-x.mean()))
        power = abs(spectrum)**2/(fs*np.dot(w,w))
        power[1:-1] *= 2.0
        amplitude = np.abs(spectrum)/w.sum()
        amplitude[1:-1] *= 2.0
        psd.append((np.fft.rfftfreq(len(x),1/fs),power,amplitude))
    freq = psd[0][0]
    power = np.mean([np.interp(freq,f,p) for f,p,_ in psd], axis=0)
    amp = np.mean([np.interp(freq,f,a) for f,_,a in psd], axis=0)
    spectra[group]=(freq,power,amp)

def save_table(path, rows):
    with path.open("w",newline="",encoding="utf-8") as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

save_table(OUT/"statistics.csv",stats)
save_table(OUT/"correlations.csv",correlations)
save_table(OUT/"spectra.csv", [dict(group=g,f_Hz=f,psd_mA2_per_Hz=p,fft_amplitude_mA=a)
    for g,(freq,power,amp) in spectra.items() for f,p,a in zip(freq,power,amp)])

colors = dict(zip(("N01","N02","N03","N04_100","N04_250","N04_500","N04_500_fast"),
                  ("#2b5362","#8059a5","#15805d","#a23e2f","#bd7510","#145ab5","#ce3d85")))
font = ImageFont.truetype("arial.ttf",16)
title = ImageFont.truetype("arial.ttf",24)
def figure(heading,axis,panels,filename):
    fig = Image.new("RGB",(1160,560),"white")
    draw = ImageDraw.Draw(fig)
    draw.text((55,18),heading,font=title,fill="#20242c")
    for p,(groups,xmax,yrange,series,caption) in enumerate(panels):
        x0,y0,w,h=68+568*p,438,480,340
        ymin,ymax=yrange
        draw.text((x0,70),caption,font=font,fill="#222")
        for i in range(6):
            x=x0+i*w/5
            y=y0-i*h/5
            draw.line((x,y0,x,y0-h),fill="#e3e7eb")
            draw.line((x0,y,x0+w,y),fill="#e3e7eb")
            draw.text((x-12,y0+5),f"{i*xmax/5:.2g}",font=font,fill="#333")
            draw.text((x0-45,y-9),f"{ymin+i*(ymax-ymin)/5:.2g}",font=font,fill="#333")
        for g in groups:
            for x,y in series(g):
                mask=x<=xmax
                points=list(zip(x0+w*x[mask]/xmax,
                                y0-h*(np.clip(y[mask],ymin,ymax)-ymin)/(ymax-ymin)))
                if len(points)>1:
                    draw.line(points,fill=colors[g],width=1)
        draw.text((x0+150,470),axis,font=font,fill="#333")
        for i,g in enumerate(groups):
            draw.text((x0+(i%3)*155,506+(i//3)*20),g,font=font,fill=colors[g])
    fig.save(OUT/filename)

power_groups=[g for g in loaded if g!="N01"]
def times(g):
    for _,fs,ch,target in loaded[g]:
        yield np.arange(len(ch["id_mA"]))/fs*1000, ch["id_mA"]-target
figure("D-axis observed current minus reference (mA)","Time in window (ms)",
       [([g for g in loaded if g=="N01"],5000,(-150,150),times,"Bus off, regular ADC"),
        (power_groups,40,(-150,150),times,"Bus on, injection-sampled records")],"time_compare.png")
def psd_series(g):
    f,p,_=spectra[g]
    yield f,10*np.log10(np.maximum(p,1e-12))
figure("D-axis single-sided Hann PSD (dB re 1 mA²/Hz)","Frequency (Hz)",
       [([g for g in loaded if g=="N01"],20,(-35,35),psd_series,"Bus off, host-observed rate"),
        (power_groups,500,(-35,35),psd_series,"Bus on, mean of trial periodograms")],"psd_compare.png")
if "N04_500_fast" in loaded:
    figure("0.50 A single-sided Hann PSD (dB re 1 mA²/Hz)","Frequency (Hz)",
           [(["N04_500","N04_500_fast"],500,(-35,35),psd_series,"Common frequency band"),
            (["N04_500_fast"],5000,(-35,35),psd_series,"10 kHz cache, full Nyquist band")],
           "psd_10k.png")
edges=np.arange(-150,160,10)
def hist(g):
    data=np.concatenate([ch["id_mA"]-target for _,_,ch,target in loaded[g]])
    vals=np.histogram(data,edges)[0]*100/len(data)
    yield (edges[:-1]+edges[1:])/2+150,vals
figure("D-axis error histogram (% of samples, bin width 10 mA)",
       "Bin center plus 150 mA",
       [([g for g in loaded if g=="N01"],300,(0,30),hist,"Bus off"),
        (power_groups,300,(0,30),hist,"Bus on")],"hist_compare.png")
