#!/usr/bin/env python3
"""Exercise the physical opposing car through Gazebo's actual rendered image."""
import argparse
import base64
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
from prepareGuganavSimulation import prepare


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary')
    parser.add_argument('--world',default='rmul_2026')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='pure-nav-rendered-aim-') as temp:
        directory=Path(temp)
        config=prepare(args.world,'lidar_chassis_robot','red',directory/'sim.yaml',True,True,calibration_plate=True)
        snapshot=directory/'aim.json'
        env=dict(os.environ,GZ_PARTITION=f'pure_nav_rendered_aim_{os.getpid()}')
        with (directory/'simulation.log').open('w+') as log:
            process=subprocess.Popen([args.binary,'--config',str(config),'--duration','5',
                '--autoaim-config',str(ROOT/'config/simulation/autoaim.yaml'),
                '--autoaim-snapshot',str(snapshot),'--snapshot',str(directory/'nav.json')],
                stdout=log,stderr=log,env=env)
            observed=set(); best=None; deadline=time.monotonic()+75
            try:
                while process.poll() is None and time.monotonic()<deadline:
                    try:
                        data=json.loads(snapshot.read_text())
                        assert data['source']=='simulation_gazebo_camera'
                        if data['solution']['status']==1 and data['detections']:
                            encoded=data['image']['data_url']
                            assert data['image']['width']==1920 and encoded.startswith('data:image/jpeg;base64,')
                            assert base64.b64decode(encoded.split(',')[1]).startswith(b'\xff\xd8')
                            observed.add(data['image']['sequence']); best=data
                    except (FileNotFoundError,json.JSONDecodeError):
                        pass
                    time.sleep(.03)
                if process.poll() is None: raise RuntimeError('rendered simulation timed out')
                log.seek(0); output=log.read()
                assert process.returncode==0,output
                assert len(observed)>=5,f'only {len(observed)} detected physical camera frames\n{output}'
                result=json.loads(output.strip().splitlines()[-1])
                result['observed_camera_frames']=len(observed)
                result['world']=args.world
                if args.output:
                    args.output.mkdir(parents=True,exist_ok=True)
                    (args.output/'autoaim.json').write_text(json.dumps(best))
                    (args.output/'camera.jpg').write_bytes(base64.b64decode(best['image']['data_url'].split(',')[1]))
                    (args.output/'navigation.json').write_bytes((directory/'nav.json').read_bytes())
                    (args.output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
                print(json.dumps(result))
            finally:
                if process.poll() is None: process.terminate()
                try: process.wait(timeout=10)
                except subprocess.TimeoutExpired: process.kill(); process.wait()

if __name__=='__main__':main()
