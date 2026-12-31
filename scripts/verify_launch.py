import importlib.util
spec = importlib.util.spec_from_file_location('lb', '/ws/launch/launch_board.launch.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
ld = m.generate_launch_description()
print('OK, entities:', len(ld.entities))
for e in ld.entities:
    s = str(e)
    if 'imu' in s.lower() or 'radar' in s.lower():
        print('FOUND:', s[:160])
