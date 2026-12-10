#!/usr/bin/env python3
"""Robustness of the VNH5019 current-sense load feed-forward (dob_gain 0 vs 0.5) over R, Kt, eta x {0.7, 1.3} and OCV
{12.6, 11.1, 9.9} V, 1 kHz, chosen gains. Writes results/dob_robust.json. Run after tune.py (4 worker processes)."""
import sys, json, itertools, os, numpy as np
from multiprocessing import Pool
sys.path.insert(0,'/home/asus_kash/swerve_metrics/masqiller_tests/pid')
import tune as T, wheelsim as ws
S=json.load(open('/home/asus_kash/swerve_metrics/masqiller_tests/pid/results/summary.json'))
def job(a):
    v,g,sc,ocv=a
    d=S['chosen'][f'vnh5019|{v}|1000']; pn=ws.motor_params(v); p=ws.motor_params(v,scale=dict(R=sc[0],Kt=sc[1],eta=sc[2]))
    kw=T.ctrl_kw(d,dob_gain=g)
    up,_=T.sc_slope(p,kw,1000.,T.W_MAX/2,ocv=ocv,pm=pn); dn,L=T.sc_slope(p,kw,1000.,T.W_MAX/2,tau=-T.SLOPE,ocv=ocv,pm=pn)
    lo,_=T.sc_low(p,kw,1000.,pm=pn); rp,_=T.sc_ramp(p,kw,1000.,ocv=ocv,pm=pn)
    vb=ocv-p['r_pack']*(p['i_elec']+2); feas=ws.capability(p,vb,T.ROLL+T.SLOPE)['w_max']>=1.1*T.W_MAX/2
    return (v,g),dict(up=up['dip'] if feas else None,uprec=up['recovery'] if feas else None,dn=dn['dip'],dnfin=abs(dn['final_err']),low=lo['p2p'],rdstd=rp['duty_std'])
def main():
  jobs=[(v,g,sc,ocv) for v in ('jgb37_520_12v_330rpm_eta06','jgb37_520_12v_107rpm_enc') for g in (0.0,0.5) for sc in [(1,1,1)]+list(itertools.product((0.7,1.3),repeat=3)) for ocv in (12.6,11.1,9.9)]
  with Pool(4) as pool: res=pool.map(job,jobs)
  from collections import defaultdict
  agg=defaultdict(list); out={}
  for k,r in res: agg[k].append(r)
  for k,rs in agg.items():
    ups=[r['up'] for r in rs if r['up'] is not None]; recs=[r['uprec'] for r in rs if r['uprec'] is not None]
    out[f'{k[0]}|{k[1]}']=dict(n_up=len(ups),up_max=max(ups),uprec_max=max(recs),dn_max=max(r['dn'] for r in rs),dn_final_err_max=max(r['dnfin'] for r in rs),low_p2p_max=max(r['low'] for r in rs),ramp_duty_std_max=max(r['rdstd'] for r in rs))
    print(k, 'n_up %d up max %.1f rec max %.2f | dn max %.1f dn final err max %.1f | low p2p max %.1f | ramp duty std max %.3f'%(len(ups),max(ups),max(recs),max(r['dn'] for r in rs),max(r['dnfin'] for r in rs),max(r['low'] for r in rs),max(r['rdstd'] for r in rs)))
  json.dump(out,open('/home/asus_kash/swerve_metrics/masqiller_tests/pid/results/dob_robust.json','w'),indent=1)

if __name__ == '__main__':
    main()
