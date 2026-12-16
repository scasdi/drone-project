#!/usr/bin/env python3
"""Make an interactive HTML report of one run_yaw_debug.sh session.

Usage (needs the ROS environment for reading the bag):
    source ~/install/setup.bash
    python3 ~/ros_ws/src/crazyflie_test/scripts/yaw_report.py /tmp/yaw_debug_<date>_<time>
    -> writes /tmp/yaw_debug_<date>_<time>/report.html  (open it in a browser)

Only reads the bag; it does not talk to the simulator or ROS.
No matplotlib needed: the charts are plain SVG drawn by JavaScript inside the HTML file.

Charts (shared time axis, one y-axis each):
  height (actual vs target) | yaw estimate | yaw rate (gyro.z) | yaw motor command
  | 4 motor PWMs | stabilizer.rtStab (physics real-time check: 1000 Hz = real time)
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from crazyflie_interfaces.msg import LogDataGeneric
from geometry_msgs.msg import PoseStamped

RATE_HZ = 50.0      # common resample rate for the charts
FLY_Z = 0.3         # [m] above this the drone counts as flying
OSC_DPS = 10.0      # |gyro.z| above this after the trajectory starts = yaw oscillation onset
CMD_LIMIT = 32000   # Mellinger clamps the yaw command to +/- 32000

# column layout of the custom topics (see config/crazysim_debug.yaml)
COLS = {
    'dbg_sp': ['tx', 'ty', 'tz', 'est_z', 'mel_thrust'],
    'dbg_motors': ['m1', 'm2', 'm3', 'm4', 'sup_info', 'thrust'],
    'dbg_yaw': ['yaw', 'gz', 'pid_yaw', 'pid_yawrate', 'pid_cmd_yaw', 'mel_cmd_yaw'],
    'dbg_yawpid': ['att_yaw_P', 'att_yaw_I', 'rate_yaw_P', 'rate_yaw_I', 'rtstab', 'pid_cmd_thrust'],
}


def read_bag(folder):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(folder / 'bag'), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    raw = {}
    while r.has_next():
        topic, data, t = r.read_next()
        _, cf, name = topic.split('/')
        if name == 'pose':
            m = deserialize_message(data, PoseStamped)
            row = [t / 1e9, m.pose.position.x, m.pose.position.y, m.pose.position.z]
        else:
            row = [t / 1e9] + list(deserialize_message(data, LogDataGeneric).values)
        raw.setdefault(cf, {}).setdefault(name, []).append(row)
    return {cf: {k: np.array(v) for k, v in topics.items()} for cf, topics in raw.items()}


def resample(cf_raw, grid):
    out = {}
    if 'pose' in cf_raw:
        a = cf_raw['pose']
        for i, c in enumerate(['x', 'y', 'z']):
            out[c] = np.interp(grid, a[:, 0], a[:, 1 + i])
    for topic, cols in COLS.items():
        if topic not in cf_raw:
            continue
        a = cf_raw[topic]
        for i, c in enumerate(cols):
            if 1 + i < a.shape[1]:
                out[c] = np.interp(grid, a[:, 0], a[:, 1 + i])
    return out


def run_stats(sig, grid, runs):
    rows = []
    for run in runs:
        a, b = run['start'], run['end']
        win = (grid >= a) & (grid <= b)
        fly = win & (sig['z'] > FLY_Z)
        if not fly.any():
            rows.append({'run': run['n'], 'flew': False})
            continue
        fa, fb = grid[fly][0], grid[fly][-1]
        f = (grid >= fa) & (grid <= fb)
        # trajectory start = target leaves the hover point by > 1 cm
        hx, hy = sig['tx'][f][0], sig['ty'][f][0]
        moved = f & (np.hypot(sig['tx'] - hx, sig['ty'] - hy) > 0.01)
        traj_t = grid[moved][0] if moved.any() else None
        onset = None
        if traj_t is not None:
            o = f & (grid >= traj_t) & (np.abs(sig['gz']) > OSC_DPS)
            onset = grid[o][0] if o.any() else None
        sat = f & (np.abs(sig['mel_cmd_yaw']) >= CMD_LIMIT - 1)
        mot = np.stack([sig[m][f] for m in ('m1', 'm2', 'm3', 'm4')])
        # fell = height dropped > 0.3 m below target while target was still >= FLY_Z
        fell = f & (sig['tz'] >= FLY_Z) & (sig['tz'] - sig['z'] > 0.3)
        before = (grid > a - 1.5) & (grid < a)
        rows.append({
            'run': run['n'], 'flew': True,
            'fly_from': fa, 'fly_to': fb,
            'yaw_on_ground_before': float(sig['yaw'][before].mean()) if before.any() else None,
            'yaw_min': float(sig['yaw'][f].min()), 'yaw_max': float(sig['yaw'][f].max()),
            'gz_max': float(np.abs(sig['gz'][f]).max()),
            'traj_start': traj_t, 'osc_onset': onset,
            'sat_s': float(sat.sum() / RATE_HZ),
            'motor_min': float(mot.min()), 'motor_max': float(mot.max()),
            'rt_min': float(sig['rtstab'][f].min()) if 'rtstab' in sig else None,
            'fell_at': float(grid[fell][0]) if fell.any() else None,
        })
    return rows


def main():
    folder = Path(sys.argv[1]).expanduser()
    runs = [{'n': int(r['run']), 'start': float(r['start_unix']), 'end': float(r['end_unix'])}
            for r in csv.DictReader(open(folder / 'runs.csv'))]
    raw = read_bag(folder)
    t_lo = min(min(v[0, 0] for v in d.values()) for d in raw.values())
    t_hi = max(max(v[-1, 0] for v in d.values()) for d in raw.values())
    grid = np.arange(t_lo, t_hi, 1.0 / RATE_HZ)

    controller = '?'
    yaml_copy = folder / 'crazyflies_sim.yaml'
    if yaml_copy.exists():
        import yaml
        fp = yaml.safe_load(open(yaml_copy))['all']['firmware_params']
        c = fp['stabilizer']['controller']
        controller = {1: 'PID', 2: 'Mellinger'}.get(c, str(c))
        if c == 2:  # show the Mellinger yaw gains used (firmware defaults if not set in the yaml)
            mel = fp.get('ctrlMel', {})
            controller += f" (kR_z {mel.get('kR_z', 60000)}, kw_z {mel.get('kw_z', 12000)}, ki_m_z {mel.get('ki_m_z', 500)})"

    drones, stats = {}, {}
    for cf in sorted(raw):
        sig = resample(raw[cf], grid)
        stats[cf] = run_stats(sig, grid, runs)
        keep = ['z', 'tz', 'yaw', 'gz', 'mel_cmd_yaw', 'pid_cmd_yaw', 'm1', 'm2', 'm3', 'm4', 'rtstab']
        drones[cf] = {k: [round(float(v), 2) for v in sig[k]] for k in keep if k in sig}

    def rel(x):
        return None if x is None else round(x - t_lo, 2)

    payload = {
        'session': folder.name, 'controller': controller, 'rate': RATE_HZ, 'cmdLimit': CMD_LIMIT,
        't': [round(float(x - t_lo), 3) for x in grid],
        'runs': [{'n': r['n'], 'start': rel(r['start']), 'end': rel(r['end'])} for r in runs],
        'drones': drones,
        'stats': {cf: [{k: (rel(v) if k in ('fly_from', 'fly_to', 'traj_start', 'osc_onset', 'fell_at') else v)
                        for k, v in row.items()} for row in rows] for cf, rows in stats.items()},
    }
    html = TEMPLATE.replace('/*__DATA__*/null', json.dumps(payload, separators=(',', ':')))
    out = folder / 'report.html'
    out.write_text(html)
    print(f'wrote {out}')
    for cf, rows in stats.items():
        for s in rows:
            print(cf, s)


TEMPLATE = r'''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Yaw debug report</title>
<style>
:root{--surface:#ffffff;--page:#f6f6f6;--text:#191919;--text2:#666666;--grid:#e6e6e6;--axis:#bdbdbd;
--band:rgba(37,125,224,0.07);--ref:#9c9c9c;--crit:#dc3c3d;
--s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#f2a600;}
@media (prefers-color-scheme: dark){:root{--surface:#191919;--page:#111111;--text:#efefef;--text2:#9c9c9c;
--grid:#2c2c2c;--axis:#4a4a4a;--band:rgba(51,140,237,0.12);--ref:#7a7a7a;--crit:#eb6263;
--s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#d28e05;}}
*{box-sizing:border-box}
body{margin:0;background:var(--page);color:var(--text);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:1200px;margin:0 auto;padding:24px 20px 60px}
h1{font-size:20px;margin:0 0 4px}
.sub{color:var(--text2);margin:0 0 18px}
.controls{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:0 0 14px;position:sticky;top:0;
background:var(--page);padding:8px 0;z-index:5}
.controls label{color:var(--text2);margin-right:4px}
button,select{font:inherit;color:var(--text);background:var(--surface);border:1px solid var(--axis);
border-radius:6px;padding:4px 10px;cursor:pointer}
button[aria-pressed="true"]{background:var(--s1);border-color:var(--s1);color:#fff}
.card{background:var(--surface);border-radius:10px;padding:12px 14px 6px;margin:0 0 12px}
.card h2{font-size:14px;margin:0;font-weight:600}
.card p{margin:2px 0 4px;color:var(--text2);font-size:12.5px}
.legend{display:flex;gap:14px;font-size:12.5px;color:var(--text2);margin:2px 0 0}
.legend span::before{content:"";display:inline-block;width:14px;height:3px;border-radius:2px;
background:var(--c);vertical-align:middle;margin-right:5px}
.legend span.dash::before{background:repeating-linear-gradient(90deg,var(--c) 0 4px,transparent 4px 7px)}
svg{display:block;width:100%;overflow:visible}
.tick text{fill:var(--text2);font-size:11px}
#tip{position:fixed;pointer-events:none;background:var(--surface);color:var(--text);border:1px solid var(--axis);
border-radius:8px;padding:8px 10px;font-size:12px;line-height:1.5;box-shadow:0 4px 14px rgba(0,0,0,.15);
display:none;z-index:10;min-width:190px}
#tip b{font-weight:600}
#tip .sw{display:inline-block;width:10px;height:3px;border-radius:2px;margin-right:6px;vertical-align:middle}
#tip .row{display:flex;justify-content:space-between;gap:14px}
#tip .k{color:var(--text2)}
table{border-collapse:collapse;width:100%;font-size:12.5px;font-variant-numeric:tabular-nums}
th,td{text-align:right;padding:5px 8px;border-bottom:1px solid var(--grid)}
th:first-child,td:first-child{text-align:left}
th{color:var(--text2);font-weight:600}
.bad{color:var(--crit);font-weight:600}
.findings{background:var(--surface);border-radius:10px;padding:12px 16px;margin:0 0 14px}
.findings li{margin:3px 0}
</style></head><body><main>
<h1>Yaw debug report</h1>
<p class="sub" id="sub"></p>
<div class="findings" id="findings"></div>
<div class="controls" role="toolbar" aria-label="View">
  <label for="drone">Drone</label><select id="drone"></select>
  <label style="margin-left:10px">Range</label><span id="ranges"></span>
</div>
<div id="charts"></div>
<div class="card"><h2>Per-run numbers</h2>
<p>Times are seconds from the start of the recording. “Oscillation onset” = first moment after the figure-8 starts that |yaw rate| exceeds 10 °/s.</p>
<div id="table"></div></div>
<div id="tip" role="tooltip"></div>
</main>
<script>
const D = /*__DATA__*/null;
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const CH = [
  {id:'z', title:'Height', unit:'m', desc:'Actual height vs. the commanded height. A drop while the target stays up = the drone fell.',
   series:[{k:'z',name:'actual',c:'--s1'},{k:'tz',name:'target',c:'--s2',dash:true}]},
  {id:'yaw', title:'Yaw estimate', unit:'°', desc:'Heading from the Kalman filter (the sim feeds it the true orientation). Should stay at 0.',
   series:[{k:'yaw',name:'yaw',c:'--s1'}]},
  {id:'gz', title:'Yaw rate (gyro z)', unit:'°/s', desc:'How fast the drone is turning. A growing back-and-forth here = unstable yaw loop.',
   series:[{k:'gz',name:'gyro z',c:'--s1'}]},
  {id:'cmd', title:'Yaw motor command', unit:'', desc:'What the controller asks the motors for, to turn. Mellinger clamps it at ±32000 (dashed): at the clamp the loop has no authority left.',
   series:[{k:'cmd',name:'yaw command',c:'--s1'}], refs:()=>[D.cmdLimit,-D.cmdLimit]},
  {id:'mot', title:'Motor PWM', unit:'', desc:'The four motor outputs (0–65535). Yaw is made by speeding up one diagonal pair and slowing the other; pinned at 0 / 65535 = lift is lost.',
   series:[{k:'m1',name:'m1',c:'--s1'},{k:'m2',name:'m2',c:'--s2'},{k:'m3',name:'m3',c:'--s3'},{k:'m4',name:'m4',c:'--s4'}], fixed:[0,65535]},
  {id:'rt', title:'Physics real-time check (stabilizer.rtStab)', unit:'Hz', desc:'Firmware loop rate = physics steps per second. 1000 Hz = the simulator keeps up with real time.',
   series:[{k:'rtstab',name:'rtStab',c:'--s1'}], refs:()=>[1000]},
];
const T = D.t; let cf = Object.keys(D.drones)[0]; let range = null;
const fmt = (v,d=1)=> v==null||isNaN(v) ? '–' : (+v).toFixed(d);

function sigs(){ const s = D.drones[cf];
  s.cmd = D.controller==='PID' ? s.pid_cmd_yaw : s.mel_cmd_yaw; return s; }

function idxRange(){ const [a,b] = range || [T[0], T[T.length-1]];
  let i0 = 0; while(i0<T.length-1 && T[i0]<a) i0++;
  let i1 = T.length-1; while(i1>0 && T[i1]>b) i1--; return [i0,i1,a,b]; }

function niceTicks(lo,hi,n){ const span=hi-lo||1, step0=span/n, mag=Math.pow(10,Math.floor(Math.log10(step0)));
  const step=[1,2,2.5,5,10].map(m=>m*mag).find(s=>span/s<=n)||10*mag; const out=[];
  for(let v=Math.ceil(lo/step)*step; v<=hi+1e-9; v+=step) out.push(+v.toFixed(10)); return out; }

const charts = [];
function build(){
  const host = document.getElementById('charts'); host.innerHTML=''; charts.length=0;
  const s = sigs(); const [i0,i1,a,b] = idxRange();
  for(const ch of CH){
    if(!ch.series.every(se=>s[se.k])) continue;
    const card = document.createElement('div'); card.className='card';
    card.innerHTML = `<h2>${ch.title}${ch.unit?` <span style="color:var(--text2);font-weight:400">[${ch.unit}]</span>`:''}</h2><p>${ch.desc}</p>`;
    if(ch.series.length>1){ const lg=document.createElement('div'); lg.className='legend';
      lg.innerHTML = ch.series.map(se=>`<span class="${se.dash?'dash':''}" style="--c:var(${se.c})">${se.name}</span>`).join(''); card.appendChild(lg);}
    const W = host.clientWidth-28, H = ch===CH[0]?166:150, m={l:56,r:10,t:ch===CH[0]?24:8,b:22};
    let lo,hi; if(ch.fixed){[lo,hi]=ch.fixed;} else { lo=Infinity; hi=-Infinity;
      for(const se of ch.series){ const arr=s[se.k]; for(let i=i0;i<=i1;i++){ if(arr[i]<lo)lo=arr[i]; if(arr[i]>hi)hi=arr[i]; } }
      for(const r of (ch.refs?ch.refs():[])){ if(Math.abs(r)<=Math.max(Math.abs(lo),Math.abs(hi))*1.6 || ch.id==='rt'){ lo=Math.min(lo,r); hi=Math.max(hi,r);} }
      const pad=(hi-lo)*0.08||1; lo-=pad; hi+=pad; }
    const x=v=>m.l+(v-a)/(b-a)*(W-m.l-m.r), y=v=>m.t+(hi-v)/(hi-lo)*(H-m.t-m.b);
    let g='';
    for(const r of D.runs){ const ra=Math.max(r.start,a), rb=Math.min(r.end,b); if(rb>ra)
      g+=`<rect x="${x(ra)}" y="${m.t}" width="${x(rb)-x(ra)}" height="${H-m.t-m.b}" fill="var(--band)"/>`+
         (ch===CH[0]?`<text x="${x(ra)+4}" y="${m.t-8}" fill="var(--text2)" font-size="11">Run ${r.n}</text>`:''); }
    for(const tv of niceTicks(lo,hi,4)) g+=`<g class="tick"><line x1="${m.l}" x2="${W-m.r}" y1="${y(tv)}" y2="${y(tv)}" stroke="var(--grid)"/><text x="${m.l-6}" y="${y(tv)+4}" text-anchor="end">${Math.abs(tv)>=10000?(tv/1000)+'k':tv}</text></g>`;
    for(const tv of niceTicks(a,b,8)) g+=`<g class="tick"><text x="${x(tv)}" y="${H-6}" text-anchor="middle">${tv}s</text></g>`;
    g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${H-m.b}" y2="${H-m.b}" stroke="var(--axis)"/>`;
    for(const r of (ch.refs?ch.refs():[])) if(r>=lo&&r<=hi) g+=`<line x1="${m.l}" x2="${W-m.r}" y1="${y(r)}" y2="${y(r)}" stroke="var(--ref)" stroke-dasharray="5 4"/>`;
    const step=Math.max(1,Math.floor((i1-i0)/(W*1.5)));
    for(const se of ch.series){ const arr=s[se.k]; let d='';
      for(let i=i0;i<=i1;i+=step){ d+=(d?'L':'M')+x(T[i]).toFixed(1)+','+y(Math.max(lo,Math.min(hi,arr[i]))).toFixed(1); }
      g+=`<path d="${d}" fill="none" stroke="var(${se.c})" stroke-width="${ch.series.length>2?1.5:2}" ${se.dash?'stroke-dasharray="6 4"':''} stroke-linejoin="round"/>`; }
    g+=`<line class="xh" y1="${m.t}" y2="${H-m.b}" stroke="var(--text2)" stroke-width="1" style="display:none"/>`;
    g+=`<rect x="${m.l}" y="0" width="${W-m.l-m.r}" height="${H}" fill="transparent" class="hit"/>`;
    const svg=document.createElementNS('http://www.w3.org/2000/svg','svg');
    svg.setAttribute('viewBox',`0 0 ${W} ${H}`); svg.setAttribute('height',H); svg.innerHTML=g;
    svg.setAttribute('role','img'); svg.setAttribute('aria-label',ch.title);
    card.appendChild(svg); host.appendChild(card); charts.push({svg,x,ch,m,W,a,b});
    const hit=svg.querySelector('.hit');
    hit.addEventListener('mousemove',ev=>hover(ev,svg,m,W,a,b));
    hit.addEventListener('mouseleave',()=>{document.getElementById('tip').style.display='none';
      charts.forEach(c=>c.svg.querySelector('.xh').style.display='none');});
  }
}

function hover(ev,svg,m,W,a,b){
  const r=svg.getBoundingClientRect(); const px=(ev.clientX-r.left)/r.width*W;
  const t=a+(px-m.l)/(W-m.l-m.r)*(b-a); let i=Math.round((t-T[0])*D.rate); i=Math.max(0,Math.min(T.length-1,i));
  const s=sigs();
  for(const c of charts){ const l=c.svg.querySelector('.xh'); const xx=c.x(T[i]); l.setAttribute('x1',xx); l.setAttribute('x2',xx); l.style.display=''; }
  const run=D.runs.find(q=>T[i]>=q.start&&T[i]<=q.end);
  const rows=[['height',fmt(s.z[i],2)+' m','--s1'],['target',fmt(s.tz[i],2)+' m','--s2'],['yaw',fmt(s.yaw[i])+' °','--s1'],
    ['yaw rate',fmt(s.gz[i])+' °/s','--s1'],['yaw cmd',fmt(s.cmd[i],0),'--s1'],
    ['m1 / m2',fmt(s.m1[i],0)+' / '+fmt(s.m2[i],0),'--s1'],['m3 / m4',fmt(s.m3[i],0)+' / '+fmt(s.m4[i],0),'--s3']];
  if(s.rtstab) rows.push(['rtStab',fmt(s.rtstab[i],0)+' Hz','--s1']);
  const tip=document.getElementById('tip');
  tip.innerHTML=`<b>t = ${fmt(T[i],2)} s</b>${run?` · run ${run.n}`:' · on ground / between runs'}`+
    rows.map(([k,v,c])=>`<div class="row"><span class="k"><span class="sw" style="background:var(${c})"></span>${k}</span><span>${v}</span></div>`).join('');
  tip.style.display='block';
  const tw=tip.offsetWidth, th=tip.offsetHeight;
  let lx=ev.clientX+16; if(lx+tw>innerWidth-8) lx=ev.clientX-tw-16;
  let ly=ev.clientY+16; if(ly+th>innerHeight-8) ly=innerHeight-th-8;
  tip.style.left=lx+'px'; tip.style.top=ly+'px';
}

function table(){
  const rows=D.stats[cf]; const f=(v,d=1)=>v==null?'–':(+v).toFixed(d);
  let h='<table><thead><tr><th>Run</th><th>Yaw on ground before [°]</th><th>Figure-8 starts [s]</th><th>Oscillation onset [s]</th><th>Yaw min / max [°]</th><th>Max |yaw rate| [°/s]</th><th>Time at yaw clamp [s]</th><th>Motor min / max</th><th>rtStab min [Hz]</th><th>Fell at [s]</th></tr></thead><tbody>';
  for(const r of rows){ if(!r.flew){h+=`<tr><td>${r.run}</td><td colspan="9">did not take off</td></tr>`;continue;}
    const delay = (r.osc_onset!=null&&r.traj_start!=null)?` (+${f(r.osc_onset-r.traj_start)} s)`:'';
    h+=`<tr><td>${r.run}</td><td>${f(r.yaw_on_ground_before)}</td><td>${f(r.traj_start)}</td><td>${f(r.osc_onset)}${delay}</td>`+
       `<td>${f(r.yaw_min)} / ${f(r.yaw_max)}</td><td>${f(r.gz_max,0)}</td><td class="${r.sat_s>0?'bad':''}">${f(r.sat_s,2)}</td>`+
       `<td>${f(r.motor_min,0)} / ${f(r.motor_max,0)}</td><td>${f(r.rt_min,0)}</td><td class="${r.fell_at!=null?'bad':''}">${r.fell_at!=null?f(r.fell_at)+' ⚠':'no'}</td></tr>`; }
  document.getElementById('table').innerHTML=h+'</tbody></table>';
}

function findings(){
  const rows=D.stats[cf].filter(r=>r.flew); const fell=rows.filter(r=>r.fell_at!=null).length;
  const rt=Math.min(...rows.map(r=>r.rt_min??1000)); const sat=rows.filter(r=>r.sat_s>0).length;
  const ons=rows.filter(r=>r.osc_onset!=null&&r.traj_start!=null).map(r=>r.osc_onset-r.traj_start);
  const li=[];
  li.push(`<b>${fell} of ${rows.length}</b> flights fell (height dropped &gt; 0.3 m below a target that was still up).`);
  li.push(`Yaw command hit the ±${D.cmdLimit} clamp in <b>${sat} of ${rows.length}</b> flights.`);
  if(ons.length) li.push(`The yaw oscillation starts <b>${Math.min(...ons).toFixed(1)}–${Math.max(...ons).toFixed(1)} s</b> after the figure-8 begins; hover before it is still.`);
  li.push(`Lowest physics rate during flight: <b>${rt.toFixed(0)} Hz</b> ${rt>950?'(≈ real time, so the simulator was keeping up)':'(below real time!)'}.`);
  document.getElementById('findings').innerHTML='<ul style="margin:0;padding-left:18px">'+li.map(x=>`<li>${x}</li>`).join('')+'</ul>';
}

function controls(){
  const sel=document.getElementById('drone'); sel.innerHTML=Object.keys(D.drones).map(k=>`<option>${k}</option>`).join('');
  sel.onchange=()=>{cf=sel.value; render();};
  const rg=document.getElementById('ranges'); const opts=[['All',null],...D.runs.map(r=>[`Run ${r.n}`,[r.start-1,r.end+1]])];
  rg.innerHTML=''; opts.forEach(([n,v],k)=>{const bt=document.createElement('button'); bt.textContent=n; bt.setAttribute('aria-pressed',k===0);
    bt.onclick=()=>{range=v; rg.querySelectorAll('button').forEach(x=>x.setAttribute('aria-pressed',x===bt)); build();}; rg.appendChild(bt); rg.append(' ');});
}
function render(){ build(); table(); findings(); }
document.getElementById('sub').textContent=`${D.session} · controller: ${D.controller} · ${D.runs.length} figure-8 runs · ${Object.keys(D.drones).length} drone(s) · hover any chart for values, pick a run to zoom`;
controls(); render(); addEventListener('resize',()=>build());
</script></body></html>
'''

if __name__ == '__main__':
    main()
