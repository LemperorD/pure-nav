import pathlib
import subprocess
import sys
import tempfile
import json

binary = pathlib.Path(sys.argv[1]).resolve()
slam_config = pathlib.Path(sys.argv[2]).resolve()
with tempfile.TemporaryDirectory(prefix='pure-nav-replay-') as tmp:
    root = pathlib.Path(tmp)
    # Preserve profile parameters without parsing YAML in the test runner.
    slam = dict(version=1, algorithm='superlio', mode='mapping', prior_map='',
        profiles={k: str(slam_config.parent / 'slam' / (k + '.yaml'))
                  for k in ('superlio', 'pointlio', 'fasterlio')},
        frames=dict(initial_pose=dict(position_m=[0,0,0], orientation_xyzw=[0,0,0,1]),
                    lidar_in_base=dict(position_m=[0,0,0], orientation_xyzw=[0,0,0,1])),
        imu=dict(gravity_mps2=9.81, max_gap_s=.05),
        map=dict(voxel_size_m=.2, max_points=200000),
        matching=dict(max_distance_m=1., plane_tolerance_m=.1, plane_eigenvalue_ratio=.1, min_matches=6),
        state=dict(validity_ms=100.))
    # A stale SLAM-level mode/map must be overridden by the application config.
    slam['mode'] = 'localization'
    slam['prior_map'] = '/nonexistent/stale-prior.xyz'
    (root / 'slam.yaml').write_text(json.dumps(slam))
    points = []
    for a in range(-4, 5):
        for b in range(-4, 5):
            points.extend([(a*.15, b*.15, 2), (2, a*.15, b*.15), (a*.15, 2, b*.15)])
    lines = ['scan 0 10000000 1 1']
    lines += [f'imu {t} 0 0 9.81 0 0 0' for t in (0, 5000000, 10000000)]
    lines += [f'point {x} {y} {z} 1 5000000' for x, y, z in points]
    (root / 'scan.txt').write_text('\n'.join(lines) + '\n')
    config = dict(version=1, mode='mapping', motion='remote', slam_config='slam.yaml',
                  prior_map='', output_map='out.xyz', scans=['scan.txt'])
    nav = root / 'navigation.yaml'
    nav.write_text(json.dumps(config))
    subprocess.run([str(binary), '--config', str(nav)], cwd='/', check=True, timeout=10)
    assert len((root / 'out.xyz').read_text().splitlines()) >= 5
    original = (root / 'out.xyz').read_bytes()
    config.update(mode='navigation', motion='autonomous', prior_map='out.xyz', output_map='')
    nav.write_text(json.dumps(config))
    subprocess.run([str(binary), '--config', str(nav), '--check-config'], cwd='/', check=True, timeout=10)
    # Products/adapters are required; no fallback that falsely claims autonomy.
    assert subprocess.run([str(binary), '--config', str(nav)], timeout=10).returncode == 1
    assert (root / 'out.xyz').read_bytes() == original
    config['backend'] = 'plugins/missing.so'
    nav.write_text(json.dumps(config))
    result = subprocess.run([str(binary), '--config', str(nav)], cwd='/',
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 1
    assert str(root / 'plugins/missing.so') in result.stderr
print('real SLAM mapping replay and mode override tests passed')
