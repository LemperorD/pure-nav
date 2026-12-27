import json
import pathlib
import subprocess
import sys
import tempfile
binary = pathlib.Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(prefix='pure-nav-replay-') as tmp:
    root = pathlib.Path(tmp)
    points = []
    for a in range(-4, 5):
        for b in range(-4, 5):
            points.extend([(a*.15, b*.15, 2), (2, a*.15, b*.15), (a*.15, 2, b*.15)])
    lines = ['scan 0 10000000 1 1']
    lines += [f'imu {t} 0 0 9.81 0 0 0' for t in (0, 5000000, 10000000)]
    lines += [f'point {x} {y} {z} 1 5000000' for x, y, z in points]
    (root / 'scan.txt').write_text('\n'.join(lines) + '\n')
    config = dict(mode='mapping', motion='remote', algorithms=dict(
        slam='superlio', planner='jps_bspline', controller='omni_pid'),
        prior_map='', output_map='out.xyz', scans=['scan.txt'], debug_snapshot='debug.json')
    nav = root / 'navigation.yaml'
    # No per-algorithm parameter file is present beside the process config.
    for algorithm in ('superlio', 'pointlio', 'fasterlio', 'fastlio2'):
        config['algorithms']['slam'] = algorithm
        nav.write_text(json.dumps(config))
        subprocess.run([str(binary), '--config', str(nav)], cwd='/', check=True, timeout=10)
        assert len((root / 'out.xyz').read_text().splitlines()) >= 5
        debug = json.loads((root / 'debug.json').read_text())
        assert debug['version'] == 1 and len(debug['map']['points']) >= 5
        assert isinstance(debug['state']['stamp_ns'], str)
        assert debug['state']['frame'] == debug['map']['frame']
    config['algorithms']['planner'] = 'unused-during-remote-mapping'
    nav.write_text(json.dumps(config))
    subprocess.run([str(binary), '--config', str(nav)], cwd='/', check=True, timeout=10)
    config['algorithms']['planner'] = 'jps_bspline'
    original = (root / 'out.xyz').read_bytes()
    config.update(mode='navigation', motion='autonomous', prior_map='out.xyz', output_map='')
    nav.write_text(json.dumps(config))
    subprocess.run([str(binary), '--config', str(nav), '--check-config'], cwd='/', check=True, timeout=10)
    assert subprocess.run([str(binary), '--config', str(nav)], timeout=10).returncode == 1
    assert (root / 'out.xyz').read_bytes() == original
    config['backend'] = 'plugins/missing.so'
    nav.write_text(json.dumps(config))
    result = subprocess.run([str(binary), '--config', str(nav)], cwd='/', capture_output=True, text=True, timeout=10)
    assert result.returncode == 1 and str(root / 'plugins/missing.so') in result.stderr
    config.pop('backend')
    config['algorithms']['planner'] = 'typo'
    nav.write_text(json.dumps(config))
    assert subprocess.run([str(binary), '--config', str(nav), '--check-config'], timeout=10).returncode == 1
    config['slam_config'] = 'forbidden.yaml'
    nav.write_text(json.dumps(config))
    assert subprocess.run([str(binary), '--config', str(nav), '--check-config'], timeout=10).returncode == 1
print('module-local algorithm selection and SLAM replay tests passed')
