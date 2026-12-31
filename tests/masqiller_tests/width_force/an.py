import csv,sys,os
R=os.path.expanduser('~/swerve_metrics/masqiller_tests/risk_suite/runs')
for t in sys.argv[1:]:
    rows=list(csv.DictReader(open(f'{R}/{t}/reconf_trace.csv' if os.path.exists(f'{R}/{t}/reconf_trace.csv') else f'{R}/{t}/drv/logs/reconf_trace.csv')))
    rows=[r for r in rows if r['width_mm'] and r['target_width_mm']]
    e=[abs(float(r['width_mm'])-float(r['target_width_mm'])) for r in rows]
    dt=[float(rows[i+1]['t'])-float(rows[i]['t']) for i in range(len(rows)-1)]+[0]
    big=sum(d for x,d in zip(e,dt) if x>30); tot=sum(dt)
    es=sorted(e); xs=[float(r['x']) for r in rows]
    leg1=max((float(r['x']) for r in rows if r['leg']=='0'),default=0)
    back=min((float(r['x']) for r in rows if r['leg']!='0'),default=None)
    print(f"{t}: {tot:.0f} s, max x out {leg1:.1f}, furthest back x {back}, final x {xs[-1]:.1f}; width error median {es[len(es)//2]:.0f} mm, p90 {es[int(.9*len(es))]:.0f}, max {es[-1]:.0f}; time >30 mm off {big:.1f} s")
