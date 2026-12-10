"""Shim: runs ../../slip/gt_logger.py unchanged except that its partition assert also accepts regress_* partitions
(the regress suite runs the slip scenarios in ROS domain 100 / gz partition regress_<tag>)."""
import os
import sys
SRC = os.path.expanduser('~/swerve_metrics/masqiller_tests/slip/gt_logger.py')
src = open(SRC).read()
OLD = "assert os.environ.get('GZ_PARTITION', '').startswith('slip')"
if OLD not in src:
    sys.exit('gt_logger.py changed: partition assert not found, refusing to run')
src = src.replace(OLD, "assert os.environ.get('GZ_PARTITION', '').startswith(('slip', 'regress'))")
exec(compile(src, SRC, 'exec'), {'__name__': '__main__', '__file__': SRC})
