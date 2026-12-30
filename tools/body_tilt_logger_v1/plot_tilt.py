#!/usr/bin/env python3
import csv,json,math,argparse
from pathlib import Path

def plot(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    path=Path(path)
    with path.open() as f: rows=list(csv.DictReader(f))
    if not rows: raise ValueError('No valid samples')
    fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True)
    for ax,columns in zip(axes,[['roll_deg','pitch_deg'],['delta_roll_deg','delta_pitch_deg']]):
        for col in columns:
            ts=[]; vs=[]
            for row in rows:
                if float(row['sample_gap_s'])>0.25: ts.append(float('nan')); vs.append(float('nan'))
                ts.append(float(row['elapsed_s'])); vs.append(float(row[col]) if row[col] else float('nan'))
            ax.plot(ts,vs,label=col,linewidth=1)
        ax.set_ylabel('Angle (deg)'); ax.grid(alpha=.3); ax.legend(loc='upper right'); ax.axhline(0,color='gray',lw=.6)
    trial=[r for r in rows if r['phase']=='trial']
    if trial:
        end=float(trial[0]['elapsed_s'])
        for ax in axes: ax.axvspan(0,end,color='gray',alpha=.12)
    axes[0].set_title('Body roll / pitch (filtered IMU + TF)')
    axes[1].set_title('Change relative to initial stationary posture')
    axes[1].set_xlabel('Elapsed time (s); shaded area = baseline')
    fig.tight_layout(); fig.savefig(path.with_name('tilt_graph.png'),dpi=180); plt.close(fig)
    summary={'trial_samples':len(trial),'gaps_over_0_25s':sum(float(r['sample_gap_s'])>.25 for r in rows)}
    for col in ['roll_deg','pitch_deg','tilt_deg','delta_roll_deg','delta_pitch_deg']:
        v=[float(r[col]) for r in trial]
        if v: summary[col]={'min':min(v),'max':max(v),'peak_absolute':max(abs(x) for x in v),'peak_to_peak':max(v)-min(v)}
    path.with_name('summary.json').write_text(json.dumps(summary,indent=2))
    print('Graph:',path.with_name('tilt_graph.png'))
if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('csv'); plot(p.parse_args().csv)
