#!/usr/bin/env python3
"""Cross-terrain EDA for MIE1050 RC car window-feature data."""
import argparse
from pathlib import Path
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

COLORS={'basement':'#377eb8','carpet':'#ff7f00','hallway':'#4daf4a'}
TERRAIN_ORDER=['basement','hallway','carpet']
MARKERS=['o','s','^','D','v','P','X','*','<','>','h','8']
FEATURES=['ax_mean','ax_std','ax_rms','ax_peak_to_peak','ay_mean','ay_std','ay_rms','ay_peak_to_peak','az_mean','az_std','az_rms','az_peak_to_peak','gx_mean','gx_std','gx_rms','gx_peak_to_peak','gy_mean','gy_std','gy_rms','gy_peak_to_peak','gz_mean','gz_std','gz_rms','gz_peak_to_peak','jerk_magnitude_rms']
AX=['ax_mean','ax_std','ax_rms','ax_peak_to_peak','ay_mean','ay_std','ay_rms','ay_peak_to_peak','az_mean','az_std','az_rms','az_peak_to_peak']
GY=['gx_mean','gx_std','gx_rms','gx_peak_to_peak','gy_mean','gy_std','gy_rms','gy_peak_to_peak','gz_mean','gz_std','gz_rms','gz_peak_to_peak']
def color(t): return COLORS.get(t,'#777777')
def label(x): return str(x).replace('_',' ').upper()
def save(fig,path): fig.tight_layout();fig.savefig(path,dpi=180,bbox_inches='tight');plt.close(fig)
def multi_box(df,features,title,path,terrains):
    fs=[f for f in features if f in df.columns]
    if not fs:return
    # A 3-column layout is substantially more report-friendly than a single row.
    ncols=3
    nrows=(len(fs)+ncols-1)//ncols
    fig,axes=plt.subplots(nrows,ncols,figsize=(14,4.2*nrows),squeeze=False)
    flat=axes.ravel()
    for ax,f in zip(flat,fs):
        data=[df.loc[df.terrain==t,f].dropna().values for t in terrains]
        bp=ax.boxplot(data,tick_labels=terrains,patch_artist=True,showfliers=True,medianprops={'color':'#222','linewidth':1.8})
        for patch,t in zip(bp['boxes'],terrains):patch.set_facecolor(color(t));patch.set_alpha(.75)
        ax.set_title(label(f),fontsize=11);ax.tick_params(axis='x',rotation=20,labelsize=9);ax.grid(axis='y',alpha=.25)
        ax.tick_params(axis='y',labelsize=9)
    for ax in flat[len(fs):]: ax.remove()
    fig.suptitle(title,fontsize=16,y=1.01)
    fig.tight_layout()
    fig.savefig(path,dpi=220,bbox_inches='tight')
    plt.close(fig)
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--input',default='master_window_features_2s.csv');p.add_argument('--output-dir',default='terrain_eda_output');p.add_argument('--sampling-rate',type=float,default=18.87);a=p.parse_args()
    inp=Path(a.input);out=Path(a.output_dir);out.mkdir(parents=True,exist_ok=True);df=pd.read_csv(inp)
    if 'terrain' not in df or 'velocity_mean' not in df:raise ValueError('CSV must contain terrain and velocity_mean columns')
    df.terrain=df.terrain.astype(str).str.lower().str.strip();df.velocity_mean=pd.to_numeric(df.velocity_mean,errors='coerce')
    unexpected=sorted(set(df.terrain)-set(TERRAIN_ORDER))
    if unexpected: print(f'Warning: excluding unexpected terrain labels: {unexpected}')
    df=df[df.terrain.isin(TERRAIN_ORDER)].copy()
    if df.empty: raise ValueError('No rows found for basement, hallway, or carpet.')
    fs=[f for f in FEATURES if f in df.columns and pd.api.types.is_numeric_dtype(df[f]) and not f.startswith('rpm')];terrains=[t for t in TERRAIN_ORDER if t in df.terrain.unique()]
    run_col='recording' if 'recording' in df else ('run' if 'run' in df else None);runs=sorted(df[run_col].astype(str).unique()) if run_col else ['all'];marker_map={r:MARKERS[i%len(MARKERS)] for i,r in enumerate(runs)}
    df.to_csv(out/'eda_input_copy.csv',index=False)
    if {'target_speed_group','window_index'}.issubset(df.columns):df.groupby(['terrain','target_speed_group'],dropna=False).agg(window_count=('window_index','count'),mean_velocity=('velocity_mean','mean'),velocity_sd=('velocity_mean','std')).reset_index().to_csv(out/'terrain_speed_window_summary.csv',index=False)
    multi_box(df,AX,'Accelerometer features by terrain (2-second windows)',out/'accelerometer_features_by_terrain.png',terrains)
    multi_box(df,GY,'Gyroscope features by terrain (2-second windows)',out/'gyroscope_features_by_terrain.png',terrains)
    for f in fs:
        if f in AX or f in GY:continue
        fig,ax=plt.subplots(figsize=(8,5));bp=ax.boxplot([df.loc[df.terrain==t,f].dropna().values for t in terrains],labels=terrains,patch_artist=True)
        for patch,t in zip(bp['boxes'],terrains):patch.set_facecolor(color(t));patch.set_alpha(.75)
        ax.set_ylabel(f);ax.set_title(f'{label(f)} by terrain');ax.grid(axis='y',alpha=.25);save(fig,out/f'box_{f}_by_terrain.png')
    for f in fs:
        fig,ax=plt.subplots(figsize=(9,6))
        for t in terrains:
            sub=df[df.terrain==t]
            if run_col:
                for r,rs in sub.groupby(sub[run_col].astype(str)):ax.scatter(rs.velocity_mean,rs[f],color=color(t),marker=marker_map[r],label=f'{t}|{r}',alpha=.72,s=38,edgecolors='white',linewidths=.35)
            else:ax.scatter(sub.velocity_mean,sub[f],color=color(t),label=t,alpha=.72,s=38)
        ax.set_xlabel('Measured mean velocity (m/s)');ax.set_ylabel(f);ax.set_title(f'{label(f)} vs measured velocity');ax.grid(alpha=.25)
        ax.legend(handles=[Line2D([0],[0],marker='o',color='w',markerfacecolor=color(t),label=t,markersize=9) for t in terrains],title='Terrain');save(fig,out/f'scatter_{f}_vs_velocity.png')
    corrfs=[f for f in fs if df[f].notna().sum()>2]
    if corrfs:
        corr=df[corrfs].corr();corr.to_csv(out/'feature_correlation_matrix.csv');fig,ax=plt.subplots(figsize=(max(10,len(corrfs)*.45),max(8,len(corrfs)*.45)));im=ax.imshow(corr.values,vmin=-1,vmax=1,aspect='auto',cmap='coolwarm');ax.set_xticks(range(len(corrfs)));ax.set_yticks(range(len(corrfs)));ax.set_xticklabels(corrfs,rotation=90,fontsize=8);ax.set_yticklabels(corrfs,fontsize=8);fig.colorbar(im,ax=ax,label='Pearson correlation');ax.set_title('Correlation matrix — candidate terrain features');save(fig,out/'feature_correlation_heatmap.png')
    means=df.groupby('terrain')[fs].mean();z=(means-means.mean(axis=0))/(means.std(axis=0,ddof=0).replace(0,pd.NA));z.to_csv(out/'terrain_feature_means_zscore.csv');fig,ax=plt.subplots(figsize=(max(10,len(fs)*.45),5));im=ax.imshow(z.values,aspect='auto',cmap='coolwarm',vmin=-2,vmax=2);ax.set_xticks(range(len(fs)));ax.set_xticklabels(fs,rotation=90,fontsize=8);ax.set_yticks(range(len(z.index)));ax.set_yticklabels(z.index);fig.colorbar(im,ax=ax,label='Feature-wise z-score');ax.set_title('Terrain comparison: standardized feature means');save(fig,out/'terrain_feature_mean_heatmap.png')
    fig,ax=plt.subplots(figsize=(9,5))
    for t in terrains:
        sub=df[df.terrain==t]
        if run_col:
            for r,rs in sub.groupby(sub[run_col].astype(str)):ax.scatter(rs.target_speed_group,rs.velocity_mean,color=color(t),marker=marker_map[r],alpha=.75)
        else:ax.scatter(sub.target_speed_group,sub.velocity_mean,color=color(t),label=t)
    ax.set_xlabel('Target speed group');ax.set_ylabel('Measured mean velocity (m/s)');ax.set_title('Actual velocity achieved across terrains and speed groups');ax.grid(alpha=.25);ax.legend(handles=[Line2D([0],[0],marker='o',color='w',markerfacecolor=color(t),label=t,markersize=9) for t in terrains]);save(fig,out/'actual_velocity_by_target_speed.png')
    df.groupby('terrain')[fs].agg(['mean','median','std']).transpose().to_csv(out/'feature_stats_by_terrain.csv')
    (out/'README.txt').write_text(f'Cross-terrain EDA outputs\nInput: {inp}\nSampling rate: {a.sampling_rate} Hz\nCombined colored accelerometer and gyroscope subplot figures; terrain-colored feature scatters with recording markers; box plots, correlation and standardized mean heatmaps.\n\nFor ML, split by recording/session, not random windows. Nyquist frequency at 18.87 Hz is 9.435 Hz.\n')
    print(f'EDA complete: {len(df)} windows, {len(fs)} features. Output: {out.resolve()}')
if __name__=='__main__':main()
