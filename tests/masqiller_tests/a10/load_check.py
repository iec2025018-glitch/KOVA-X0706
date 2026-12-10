"""A10 load test: wait 5 s (wall) after the controllers are up, then print REPORT {} and the body pose."""
import subprocess, time
time.sleep(5)
print('REPORT {}', flush=True)
print(subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=30).stdout, flush=True)
