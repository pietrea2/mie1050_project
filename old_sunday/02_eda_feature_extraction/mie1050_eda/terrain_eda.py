#!/usr/bin/env python3
"""Cross-terrain EDA for MIE1050 RC car window-feature data (nominal 18.87 Hz)."""
import argparse, os, re, warnings
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

TERRAIN_COL='terrain'; SPEED_COL='velocity_mean';
BASE_FEATURES=['ax_mean','ax_std','ax_rms','ax_peak_to_peak','ay_mean','ay_std','ay_rms','ay_peak_to_peak','az_mean','az_std','az_rms','az_peak_to_peak','gx_mean','gx_std','gx_rms','gx_peak_to_peak','gy_mean','gy_std','gy_rms','gy_peak_to_peak','gz_mean','gz_std','gz_rms','gz_peak_to_peak','jerk_magnitude_rms']

def clean_label(s): return str(s).replace('_',' ').upper()
def savefig(path): plt.tight_layout(); plt.savefig(path,dpi=180,bbox_inches='tight'); plt.close()
def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--input',default='master_window_features_2s.csv',help='Input window features CSV')
 p.add_argument('--output-dir',default='terrain_eda_output')
 p.add_argument('--sampling-rate',type=float,default=18.87)
 args=p.parse_args(); inp=Path(args.input); out=Path(args.output_dir); out.mkdir(parents=True,exist_ok=True)
 df=pd.read_csv(inp)
 if 'terrain' not in df: raise ValueError('Input CSV needs a terrain column')
 if SPEED_COL not in df: raise ValueError('Input CSV needs velocity_mean (actual measured velocity)')
 df[TERRAIN_COL]=df[TERRAIN_COL].astype(str).str.lower().str.strip()
 df['velocity_mean']=pd.to_numeric(df['velocity_mean'],errors='coerce')
 numeric=[c for c in BASE_FEATURES if c in df.columns and pd.api.types.is_numeric_dtype(df[c])]
 # Explicitly exclude velocity and RPM from terrain-only sensor feature list to avoid direct speed leakage.
 terrain_features=[c for c in numeric if not c.startswith('rpm') and c not in ['velocity_mean']]
 # Summary by terrain and speed condition (window-level descriptive statistics).
 summary=df.groupby(['terrain','target_speed_group'],dropna=False).agg(window_count=('window_index','count'),mean_velocity=('velocity_mean','mean'),velocity_sd=('velocity_mean','std')).reset_index()
 summary.to_csv(out/'terrain_speed_window_summary.csv',index=False)
 df.to_csv(out/'eda_input_copy.csv',index=False)
 # feature distributions by terrain (boxplots)
 for feat in terrain_features:
  vals=[df.loc[df.terrain==t,feat].dropna().values for t in sorted(df.terrain.unique())]
  if not any(len(v) for v in vals): continue
  plt.figure(figsize=(8,5)); plt.boxplot(vals,tick_labels=sorted(df.terrain.unique()),showfliers=True)
  plt.ylabel(feat); plt.xlabel('Terrain'); plt.title(f'{clean_label(feat)} by terrain (2-second windows)'); plt.grid(axis='y',alpha=.25)
  savefig(out/f'box_{feat}_by_terrain.png')
 # Feature-vs-measured velocity, terrain-colored via separate series
 for feat in terrain_features:
  if feat not in df: continue
  plt.figure(figsize=(8,5))
  for t in sorted(df.terrain.unique()):
   sub=df[df.terrain==t]; plt.scatter(sub.velocity_mean,sub[feat],label=t,alpha=.65,s=24)
  plt.xlabel('Measured mean velocity (m/s)'); plt.ylabel(feat); plt.title(f'{clean_label(feat)} vs measured velocity'); plt.legend(); plt.grid(alpha=.25)
  savefig(out/f'scatter_{feat}_vs_velocity.png')
 # Combined standardized feature correlation heatmap, exclude terrain labels/speed/rpm.
 corr_feats=[c for c in terrain_features if c in df and df[c].notna().sum()>2]
 if corr_feats:
  corr=df[corr_feats].corr()
  corr.to_csv(out/'feature_correlation_matrix.csv')
  fig,ax=plt.subplots(figsize=(max(10,len(corr_feats)*.45),max(8,len(corr_feats)*.45)))
  im=ax.imshow(corr.values,vmin=-1,vmax=1,aspect='auto'); ax.set_xticks(range(len(corr_feats)));ax.set_yticks(range(len(corr_feats)));ax.set_xticklabels(corr_feats,rotation=90,fontsize=8);ax.set_yticklabels(corr_feats,fontsize=8);fig.colorbar(im,ax=ax,label='Pearson correlation');ax.set_title('Correlation matrix — candidate terrain features');savefig(out/'feature_correlation_heatmap.png')
 # Mean feature heatmap across terrains after z-score scaling feature-wise for visual comparison
 if terrain_features:
  means=df.groupby('terrain')[terrain_features].mean()
  z=(means-means.mean(axis=0))/(means.std(axis=0,ddof=0).replace(0,np.nan))
  z.to_csv(out/'terrain_feature_means_zscore.csv')
  fig,ax=plt.subplots(figsize=(max(10,len(terrain_features)*.45),5)); im=ax.imshow(z.values,aspect='auto',cmap='coolwarm',vmin=-2,vmax=2)
  ax.set_xticks(range(len(terrain_features)));ax.set_xticklabels(terrain_features,rotation=90,fontsize=8);ax.set_yticks(range(len(z.index)));ax.set_yticklabels(z.index);fig.colorbar(im,ax=ax,label='Feature-wise z-score across terrain means');ax.set_title('Terrain comparison: feature means (standardized for visualization)');savefig(out/'terrain_feature_mean_heatmap.png')
 # speed group distributions across terrain
 plt.figure(figsize=(9,5))
 for t in sorted(df.terrain.unique()):
  sub=df[df.terrain==t]; plt.scatter(sub.target_speed_group,sub.velocity_mean,label=t,alpha=.65)
 plt.xlabel('Target speed group');plt.ylabel('Measured mean velocity (m/s)');plt.title('Actual velocity achieved across terrains and speed groups');plt.legend();plt.grid(alpha=.25);savefig(out/'actual_velocity_by_target_speed.png')
 # Per-terrain feature summary and pairwise data tables
 feature_stats=df.groupby('terrain')[terrain_features].agg(['mean','median','std']).transpose();feature_stats.to_csv(out/'feature_stats_by_terrain.csv')
 # README with caution about speed and grouped validation
 (out/'README.txt').write_text(f'''Cross-terrain EDA outputs\n\nInput: {inp}\nWindow length: as recorded in the CSV (expected 2 seconds)\nSampling rate provided by user: {args.sampling_rate} Hz\n\nPlots include feature distributions by terrain, feature vs measured velocity,\nterrain mean feature heatmap, feature correlation heatmap, and actual velocity\nvs target speed group.\n\nIMPORTANT: These are exploratory plots, not model evaluation. Windows from the\nsame recording are correlated. For future ML, split by recording/session (groups),\nnot random windows. Terrain features plotted here omit RPM and velocity as direct\nfeatures; velocity is used as the x-axis in speed plots. Terrain may still be\nconfounded by speed, and speeds may not overlap evenly across terrains.\n\nSampling rate of 18.87 Hz is low for conventional vibration frequency analysis.\nTime-domain statistics are appropriate exploratory features; do not interpret\nfrequency-domain features without confirming sampling, sensor filtering, and aliasing.\n''')
 print(f'EDA complete. {len(df)} windows, {len(terrain_features)} candidate features. Output: {out.resolve()}')
if __name__=='__main__': main()
