import pathlib
import subprocess
import sys
import tempfile

exe = str(pathlib.Path(sys.argv[1]).resolve())


def run(args, ok):
    result = subprocess.run([exe, *args], capture_output=True, text=True, timeout=20)
    assert (result.returncode == 0) == ok, result.stdout + result.stderr
    return result.stdout + result.stderr


with tempfile.TemporaryDirectory() as directory:
    root = pathlib.Path(directory)
    assert "Usage:" in run(["--help"], True)
    output = run(["--check-config"], True)
    assert "simulation config valid" in output
    for args in (["--unknown"], ["--config"], ["--steps"], ["--steps", "0"],
                 ["--steps", "-1"], ["--steps", "2x"],
                 ["--steps", "18446744073709551616"]):
        run(args, False)
    run(["--config", str(root / "missing.yaml"), "--check-config"], False)
    # Relative world paths resolve against the configuration, not the cwd.
    world = root / "empty.world"
    world.write_text('<sdf version="1.6"><world name="test"/></sdf>')
    valid = 'version: 1\nbackend: gazebo_classic\nworld: empty.world\nmodel: robot\nstep_size_s: 0.001\n'
    config = root / "simulation.yaml"
    config.write_text(valid)
    run(["--config", str(config), "--check-config"], True)
    for invalid in (valid + 'typo: 1\n', valid + 'model: duplicate\n',
                    valid.replace('gazebo_classic', 'unknown'),
                    valid.replace('0.001', '.nan'),
                    valid.replace('empty.world', 'missing.world'),
                    valid.replace('model: robot', 'model: ""'),
                    valid + 'base_height_m: -.1\n',
                    valid + 'base_height_m: .nan\n'):
        config.write_text(invalid)
        run(["--config", str(config), "--check-config"], False)
    output = run(["--config", sys.argv[2], "--check-config"], True)
    if "gazebo_classic_available=0" in output:
        assert "backend unavailable" in run(["--config", sys.argv[2], "--steps", "1", "--fast"], False)
    else:
        assert "steps=10" in run(["--config", sys.argv[2], "--steps", "10", "--fast"], True)
