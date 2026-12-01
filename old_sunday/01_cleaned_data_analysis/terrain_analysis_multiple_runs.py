#!/usr/bin/env python3
"""Grouped terrain analysis for MIE1050 RC-car sensor recordings.

Filename convention recognized (flexible): rec_<session>_<terrain>_speed_<N>[_test_<run>].txt
The terrain is inferred as the last token before 'speed'; target_speed is the speed number.
Runs remain independent for feature statistics, but are grouped for condition summaries/plots.
"""
import argparse, glob, os, re
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

COLS=["time_us","ax","ay","az","gx","gy","gz","rpm","velocity"]
SENSORS=["ax","ay","az","gx","gy","gz"]
SIGS=SENSORS+["velocity"]
LABELS={"ax":"Accel X (g)","ay":"Accel Y (g)","az":"Accel Z (g)",
        "gx":"Gyro X (deg/s)","gy":"Gyro Y (deg/s)","gz":"Gyro Z (deg/s)",
        "velocity":"Wheel velocity (m/s)"}


def load_file(path):
    rows=[]
    with open(path,"r",errors="replace") as f:
        for line in f:
            line=line.strip()
            if not line or line.startswith("#"): continue
            nums=re.findall(r"[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?",line)
            if len(nums)>=9:
                try: rows.append([float(x) for x in nums[:9]])
                except ValueError: pass
    df=pd.DataFrame(rows,columns=COLS)
    if not len(df): return df
    df=df.dropna().reset_index(drop=True)
    df["time_s"]=(df.time_us-df.time_us.iloc[0])/1e6
    return df


def metadata(path):
    name=os.path.basename(path)
    stem=os.path.splitext(name)[0]
    m=re.search(r"^(?:rec_)?(.+?)_speed_(\d+)(?:_test_(\d+))?$",stem,re.I)
    if m:
        prefix=m.group(1); speed=int(m.group(2)); run=m.group(3)
        terrain=prefix.split("_")[-1]
        session=prefix
        return terrain, speed, (int(run) if run else 1), session
    return "unknown", np.nan, 1, stem


def mad_outliers(x, threshold=3.5):
    x=np.asarray(x,dtype=float); med=np.nanmedian(x); mad=np.nanmedian(np.abs(x-med))
    if mad==0 or not np.isfinite(mad): return np.zeros(len(x),dtype=bool)
    return np.abs(0.6745*(x-med)/mad)>threshold


def features(df):
    row={}
    dt=np.diff(df.time_s.to_numpy()); dt=dt[np.isfinite(dt)& (dt>0)]
    meddt=np.median(dt) if len(dt) else np.nan
    row["duration_s"]=float(df.time_s.iloc[-1]); row["sample_count"]=len(df)
    row["sampling_rate_hz_est"]=float(1/meddt) if len(dt) else np.nan
    row["timestamp_gap_count"]=int(np.sum(dt>1.5*meddt)) if len(dt) and meddt>0 else 0
    for s in SIGS:
        x=df[s].to_numpy(dtype=float)
        row[f"{s}_mean"]=float(np.mean(x)); row[f"{s}_std"]=float(np.std(x,ddof=1)) if len(x)>1 else 0.
        row[f"{s}_rms"]=float(np.sqrt(np.mean(x*x))); row[f"{s}_min"]=float(np.min(x)); row[f"{s}_max"]=float(np.max(x))
        row[f"{s}_peak_to_peak"]=float(np.max(x)-np.min(x)); row[f"{s}_mad_outliers"]=int(mad_outliers(x).sum())
    row["rpm_mean"]=float(df.rpm.mean()); row["rpm_std"]=float(df.rpm.std())
    return row


def window_features(df, window_s, terrain, target_speed, run, recording):
    out=[]; start=0.0; end=float(df.time_s.iloc[-1])
    while start+window_s<=end+1e-9:
        chunk=df[(df.time_s>=start)&(df.time_s<start+window_s)]
        if len(chunk)>=3:
            chunk=chunk.copy(); chunk["time_s"]-=start
            f=features(chunk); f.update(terrain=terrain,target_speed=target_speed,run=run,recording=recording,
                                   window_start_s=start,window_end_s=start+window_s)
            out.append(f)
        start+=window_s
    return out


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--input-dir",default="."); ap.add_argument("--pattern",default="rec_*_speed_*.txt")
    ap.add_argument("--output-dir",default="terrain_analysis"); ap.add_argument("--window",type=float,default=2.0,help="Window length for ML feature dataset (seconds)")
    args=ap.parse_args(); os.makedirs(args.output_dir,exist_ok=True)
    paths=sorted(glob.glob(os.path.join(args.input_dir,args.pattern)))
    if not paths: raise SystemExit("No matching recordings found. Check input-dir and pattern.")
    data={}; feat=[]; outlier_rows=[]; win_rows=[]; metadata_rows=[]
    for path in paths:
        df=load_file(path)
        if not len(df): print("Skipping empty/unparsed file:",path); continue
        name=os.path.basename(path); terrain,target_speed,run,session=metadata(path)
        data[name]=df; f=features(df)
        f.update(recording=name,terrain=terrain,target_speed=target_speed,run=run,session=session)
        feat.append(f); metadata_rows.append({"recording":name,"terrain":terrain,"target_speed":target_speed,"run":run,"session":session})
        win_rows.extend(window_features(df,args.window,terrain,target_speed,run,name))
        for s in SIGS:
            mask=mad_outliers(df[s].to_numpy())
            for idx in np.where(mask)[0]:
                outlier_rows.append({"recording":name,"terrain":terrain,"target_speed":target_speed,"run":run,
                    "signal":s,"row_index":int(idx),"time_s":float(df.time_s.iloc[idx]),"value":float(df[s].iloc[idx])})
    feature_df=pd.DataFrame(feat)
    feature_df.to_csv(os.path.join(args.output_dir,"per_run_features.csv"),index=False)
    pd.DataFrame(outlier_rows).to_csv(os.path.join(args.output_dir,"outlier_report.csv"),index=False)
    pd.DataFrame(metadata_rows).to_csv(os.path.join(args.output_dir,"recording_metadata.csv"),index=False)
    pd.DataFrame(win_rows).to_csv(os.path.join(args.output_dir,"window_features.csv"),index=False)

    # Group repeat runs by terrain and target speed. Summarize numeric features across runs.
    group_cols=["terrain","target_speed"]
    numeric=[c for c in feature_df.select_dtypes(include=np.number).columns if c not in ["target_speed","run"]]
    grouped=feature_df.groupby(group_cols,dropna=False)
    summary=grouped[numeric].agg(["mean","median","std"])
    summary.columns=[f"{col}_{stat}" for col,stat in summary.columns]
    summary.insert(0,"run_count",grouped.size())
    summary.reset_index().to_csv(os.path.join(args.output_dir,"condition_summary.csv"),index=False)

    # Condition-overlay plots: concatenate run traces visually with a gap and synthetic axis.
    for (terrain,speed), names_df in feature_df.groupby(group_cols,dropna=False):
        names=names_df.recording.tolist();
        if not names: continue
        fig,axes=plt.subplots(len(SIGS),1,figsize=(14,18),sharex=True)
        offset=0; gap=1.0
        for name in names:
            df=data[name]
            for ax,s in zip(axes,SIGS): ax.plot(df.time_s+offset,df[s],linewidth=1,label=name)
            offset+=float(df.time_s.iloc[-1])+gap
        for ax,s in zip(axes,SIGS): ax.set_ylabel(LABELS[s]); ax.grid(True,alpha=.3); ax.legend(fontsize=7)
        axes[-1].set_xlabel("Concatenated display time (s; runs separated by gaps, not continuous driving)")
        fig.suptitle(f"{terrain} — target speed {speed} — repeated runs",fontsize=14); fig.tight_layout()
        safe=f"{terrain}_speed_{speed}".replace("/","_")
        fig.savefig(os.path.join(args.output_dir,f"overlay_{safe}.png"),dpi=180,bbox_inches="tight"); plt.close(fig)

    # Feature vs measured average speed across individual runs.
    x=feature_df["velocity_mean"]
    for s in SENSORS:
        y=feature_df[f"{s}_std"]
        plt.figure(figsize=(8,5)); plt.scatter(x,y)
        for i,n in enumerate(feature_df["recording"]): plt.annotate(n,(x.iloc[i],y.iloc[i]),fontsize=7)
        plt.xlabel("Mean wheel velocity (m/s)"); plt.ylabel(f"{s} standard deviation")
        plt.title(f"{s}: variability vs measured speed"); plt.grid(alpha=.3); plt.tight_layout()
        plt.savefig(os.path.join(args.output_dir,f"{s}_std_vs_speed.png"),dpi=180); plt.close()

    print(f"Processed {len(data)} recordings. Outputs: {args.output_dir}")
    print("Per-run summary:")
    cols=["recording","terrain","target_speed","run","duration_s","velocity_mean","velocity_std","sampling_rate_hz_est"]
    print(feature_df[cols].to_string(index=False))
    print("\nCondition summary:")
    print(summary.reset_index()[group_cols+["run_count"]].to_string(index=False))

if __name__=="__main__": main()
