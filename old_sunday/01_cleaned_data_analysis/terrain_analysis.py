
#!/usr/bin/env python3
"""
Terrain-test analysis pipeline for MIE1050 RC car recordings.
Expected columns:
time_us, ax, ay, az, gx, gy, gz, rpm, velocity
Run:
  python terrain_analysis.py --input-dir ./recordings --pattern "rec_*_speed_*.txt" --output-dir analysis
"""
import argparse, glob, os, re
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

COLS=["time_us","ax","ay","az","gx","gy","gz","rpm","velocity"]
SENSORS=["ax","ay","az","gx","gy","gz"]
LABELS={"ax":"Accel X (g)","ay":"Accel Y (g)","az":"Accel Z (g)",
        "gx":"Gyro X (deg/s)","gy":"Gyro Y (deg/s)","gz":"Gyro Z (deg/s)",
        "velocity":"Wheel velocity (m/s)"}

def load_file(path):
    rows=[]
    with open(path, "r", errors="replace") as f:
        for line in f:
            line=line.strip()
            if not line or line.startswith("#"): continue
            nums=re.findall(r"[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?",line)
            if len(nums)>=9:
                rows.append([float(x) for x in nums[:9]])
    df=pd.DataFrame(rows,columns=COLS)
    if len(df)==0: return df
    df=df.dropna()
    df["time_s"]=(df.time_us-df.time_us.iloc[0])/1e6
    return df

def mad_outliers(x, threshold=3.5):
    x=np.asarray(x, dtype=float)
    med=np.nanmedian(x)
    mad=np.nanmedian(np.abs(x-med))
    if mad==0 or not np.isfinite(mad):
        return np.zeros(len(x), dtype=bool)
    return np.abs(0.6745*(x-med)/mad)>threshold

def features(df):
    row={}
    dt=np.diff(df.time_s.to_numpy())
    dt=dt[np.isfinite(dt)& (dt>0)]
    row["duration_s"]=float(df.time_s.iloc[-1])
    row["sample_count"]=len(df)
    row["sampling_rate_hz_est"]=float(1/np.median(dt)) if len(dt) else np.nan
    row["timestamp_gap_count"]=int(np.sum(dt>1.5*np.median(dt))) if len(dt) else 0
    for s in SENSORS+["velocity"]:
        x=df[s].to_numpy(dtype=float)
        row[f"{s}_mean"]=float(np.mean(x))
        row[f"{s}_std"]=float(np.std(x,ddof=1)) if len(x)>1 else 0.
        row[f"{s}_rms"]=float(np.sqrt(np.mean(x*x)))
        row[f"{s}_min"]=float(np.min(x))
        row[f"{s}_max"]=float(np.max(x))
        row[f"{s}_peak_to_peak"]=float(np.max(x)-np.min(x))
        row[f"{s}_mad_outliers"]=int(mad_outliers(x).sum())
    row["rpm_mean"]=float(df.rpm.mean())
    row["rpm_std"]=float(df.rpm.std())
    return row

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--input-dir",default=".")
    ap.add_argument("--pattern",default="rec_*_speed_*.txt")
    ap.add_argument("--output-dir",default="terrain_analysis")
    args=ap.parse_args()
    os.makedirs(args.output_dir,exist_ok=True)
    paths=sorted(glob.glob(os.path.join(args.input_dir,args.pattern)))
    if not paths: raise SystemExit("No matching recordings found. Check input-dir and pattern.")
    data={}
    feat=[]
    outlier_rows=[]
    for path in paths:
        df=load_file(path)
        if not len(df): print("Skipping empty/unparsed file:",path); continue
        name=os.path.basename(path)
        data[name]=df
        f=features(df); f["recording"]=name
        feat.append(f)
        for s in SENSORS+["velocity"]:
            mask=mad_outliers(df[s].to_numpy())
            for idx in np.where(mask)[0]:
                outlier_rows.append({"recording":name,"signal":s,"row_index":int(idx),
                    "time_s":float(df.time_s.iloc[idx]),"value":float(df[s].iloc[idx])})
    feature_df=pd.DataFrame(feat)
    feature_df.to_csv(os.path.join(args.output_dir,"feature_summary.csv"),index=False)
    pd.DataFrame(outlier_rows).to_csv(os.path.join(args.output_dir,"outlier_report.csv"),index=False)
    # overlay raw signals; separate subplot per channel, same scale across recordings
    sigs=SENSORS+["velocity"]
    fig,axes=plt.subplots(len(sigs),1,figsize=(14,18),sharex=False)
    for ax,s in zip(axes,sigs):
        for name,df in data.items():
            ax.plot(df.time_s,df[s],label=name,linewidth=1)
        ax.set_ylabel(LABELS[s]); ax.grid(True,alpha=.3); ax.legend(fontsize=7,ncol=3)
    axes[-1].set_xlabel("Elapsed time (s)")
    fig.suptitle("Terrain recordings — sensor overlay",fontsize=15)
    fig.tight_layout()
    fig.savefig(os.path.join(args.output_dir,"sensor_overlay.png"),dpi=180,bbox_inches="tight")
    plt.close(fig)
    # feature-versus-speed plots using mean velocity
    x=feature_df["velocity_mean"]
    for s in SENSORS:
        y=feature_df[f"{s}_std"]
        plt.figure(figsize=(7,5)); plt.scatter(x,y)
        for i,n in enumerate(feature_df["recording"]): plt.annotate(n,(x.iloc[i],y.iloc[i]),fontsize=8)
        plt.xlabel("Mean wheel velocity (m/s)"); plt.ylabel(f"{s} standard deviation")
        plt.title(f"{s}: variability vs mean speed"); plt.grid(alpha=.3)
        plt.tight_layout(); plt.savefig(os.path.join(args.output_dir,f"{s}_std_vs_speed.png"),dpi=180)
        plt.close()
    print("Processed",len(data),"recordings. Output:",args.output_dir)
    print(feature_df[["recording","duration_s","velocity_mean","velocity_std","sampling_rate_hz_est"]].to_string(index=False))
if __name__=="__main__": main()
