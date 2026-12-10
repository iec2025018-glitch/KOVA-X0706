"""elev_climb10-style check with a chosen attitude source (inside harness.sh, domain 109 / loc_*).

Runs the planning agent's elev_test.py unchanged (localization.launch + terrain.launch, drive up the C1 10 deg
board) with MASQILLER_ATTITUDE_SOURCE=$ELEV_ATT (gt | filtered | fused) set for that test only, so the
elevation mapper takes roll/pitch from the estimator; att_log.py records ground truth + every attitude topic
meanwhile (data/<TAG>.jsonl; analyze.py --att). Env: ELEV_ATT, DRIVE (default "0.2,0,13"), EDGE_X (1.0)."""
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ELEV = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/elev_test.py')
assert os.environ.get('ROS_DOMAIN_ID') == '109' and os.environ.get('GZ_PARTITION', '').startswith('loc_')

log = subprocess.Popen([sys.executable, os.path.join(HERE, 'att_log.py')], start_new_session=True)
time.sleep(3)
env = dict(os.environ)
env['MASQILLER_ATTITUDE_SOURCE'] = os.environ.get('ELEV_ATT', 'gt')
env.setdefault('DRIVE', '0.2,0,13')
env.setdefault('EDGE_X', '1.0')
print(f'elev_att: attitude_source={env["MASQILLER_ATTITUDE_SOURCE"]}', flush=True)
rc = subprocess.call([sys.executable, ELEV], env=env)
time.sleep(2)
os.killpg(log.pid, signal.SIGINT)
try:
    log.wait(10)
except subprocess.TimeoutExpired:
    os.killpg(log.pid, signal.SIGKILL)
sys.exit(rc)
