import time; print('holding', flush=True); time.sleep(float(__import__('os').environ.get('HOLDS', '900'))); print('REPORT {}')
