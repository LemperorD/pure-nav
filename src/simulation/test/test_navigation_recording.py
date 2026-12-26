#!/usr/bin/env python3
"""Verify automatic Gazebo recording and sentry sensor timing in MCAP."""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import zlib

MAGIC = bytes([0x89]) + b'MCAP0\r\n'


def parse_mcap(path):
    data = path.read_bytes()
    assert data[:8] == MAGIC and data[-8:] == MAGIC, 'bad MCAP magic'
    offset, schemas, channels, messages = 8, {}, {}, []
    while offset + 9 <= len(data):
        opcode, length = struct.unpack_from('<BQ', data, offset)
        body = offset + 9
        assert body + length <= len(data), 'truncated MCAP record'
        if opcode == 0x03:
            cursor = body
            schema_id = struct.unpack_from('<H', data, cursor)[0]
            cursor += 2
            name_len = struct.unpack_from('<I', data, cursor)[0]
            cursor += 4
            name = data[cursor:cursor + name_len].decode()
            cursor += name_len
            encoding_len = struct.unpack_from('<I', data, cursor)[0]
            cursor += 4
            encoding = data[cursor:cursor + encoding_len].decode()
            schemas[schema_id] = (name, encoding)
        elif opcode == 0x04:
            cursor = body
            channel_id, schema_id = struct.unpack_from('<HH', data, cursor)
            cursor += 4
            topic_len = struct.unpack_from('<I', data, cursor)[0]
            cursor += 4
            topic = data[cursor:cursor + topic_len].decode()
            cursor += topic_len
            encoding_len = struct.unpack_from('<I', data, cursor)[0]
            cursor += 4
            encoding = data[cursor:cursor + encoding_len].decode()
            channels[channel_id] = (topic, schema_id, encoding)
        elif opcode == 0x05:
            channel_id, _sequence, log_time = struct.unpack_from('<HIQ', data, body)
            messages.append((channels[channel_id][0], log_time,
                             data[body + 22:body + length]))
        elif opcode == 0x0F:
            crc = struct.unpack_from('<I', data, body)[0]
            assert crc == zlib.crc32(data[:offset]) & 0xFFFFFFFF, 'DataEnd CRC mismatch'
        elif opcode == 0x02:
            summary_start, offset_start, summary_crc = struct.unpack_from('<QQI', data, body)
            assert summary_start == offset_start == summary_crc == 0, 'Footer invalid'
            assert body + length == len(data) - 8, 'trailing bytes after Footer'
            break
        offset = body + length
    return schemas, channels, messages


def run(binary, config, directory, *args):
    result = subprocess.run(
        [str(binary), '--config', str(config), '--snapshot',
         str(Path(directory) / 'navigation.json'), '--fast', *args],
        capture_output=True, text=True, timeout=90)
    assert result.returncode == 0, result.stdout[-2000:] + result.stderr[-4000:]
    report = json.loads(result.stdout.strip().splitlines()[-1])
    return report


root = Path(__file__).resolve().parents[3]
binary = Path(sys.argv[1])
if sys.argv[2:] == ['--sentry']:
    with tempfile.TemporaryDirectory(prefix='pure-nav-sentry-') as directory:
        subprocess.run([str(binary), '--record', directory], check=True, timeout=20)
        (file,) = Path(directory).glob('*.mcap')
        _, _, messages = parse_mcap(file)
        stamps = {}
        for topic, time, _ in messages:
            stamps.setdefault(topic, []).append(time)
        start = stamps['/pn/imu'][0]
        assert stamps['/pn/imu'] == [start + n * 2_000_000 for n in range(501)]
        assert stamps['/pn/state'] == [start + n * 100_000_000 for n in range(1, 11)]
        assert stamps['/pn/scan'] == stamps['/pn/state'][::2]
    sys.exit(0)

config = Path(sys.argv[2]) if len(sys.argv) > 2 else root / 'config/simulation.yaml'
with tempfile.TemporaryDirectory(prefix='pure-nav-recording-sim-') as directory:
    stationary = Path(directory) / 'stationary'
    report = run(binary, config, directory, '--duration', '2',
                 '--record', str(stationary),
                 '--record-stationary-stop', '0.5',
                 '--record-start-motion', '0.2',
                 '--record-event-hold', '0.2')
    assert report['recording_files'] == 0, report
    assert not list(stationary.glob('*.mcap')), 'stationary vehicle wrote a file'

    moving = Path(directory) / 'moving'
    report = run(binary, config, directory, '--duration', '13', '--goal',
                 '-3.8', '3.5', '--require-arrival',
                 '--record', str(moving),
                 '--record-stationary-stop', '3',
                 '--record-start-motion', '0.2',
                 '--record-event-hold', '0.2')
    assert report['arrived'], report
    assert report['recording_files'] == 1, report
    files = list(moving.glob('*.mcap'))
    assert len(files) == 1, files
    schemas, channels, messages = parse_mcap(files[0])
    topics = {topic for topic, _, _ in channels.values()}
    for topic in ('/pn/state', '/pn/command', '/pn/event', '/pn/pose',
                  '/pn/scan', '/pn/terrain', '/pn/global_route',
                  '/pn/local_trajectory', '/pn/recording'):
        assert topic in topics, (topic, sorted(topics))
    counts = {}
    for topic, _, _ in messages:
        counts[topic] = counts.get(topic, 0) + 1
    for topic in ('/pn/state', '/pn/command', '/pn/pose', '/pn/scan',
                  '/pn/terrain', '/pn/global_route', '/pn/local_trajectory'):
        assert counts.get(topic, 0) > 0, (topic, counts)
    for topic, _, payload in messages:
        try:
            decoded = json.loads(payload)
        except ValueError as error:
            raise AssertionError(f'invalid JSON on {topic}') from error
        if topic in ('/pn/global_route', '/pn/local_trajectory'):
            for waypoint in decoded['waypoints']:
                assert {'x', 'y', 'z', 'qx', 'vx', 't'} <= waypoint.keys(), (topic, waypoint)
        if topic == '/pn/dynamic_obstacles':
            assert not decoded['obstacles'], (
                'static-only Gazebo scan produced false dynamic tracks', decoded)
    schema_names = {name for name, _ in schemas.values()}
    assert {'foxglove.PointCloud', 'foxglove.FrameTransform',
            'pure_nav.NavigationState'} <= schema_names, schema_names
    events = [json.loads(data) for topic, _, data in messages
              if topic == '/pn/recording']
    started = [event for event in events if event['event'] == 'started']
    stopped = [event for event in events if event['event'] == 'stopped']
    assert any(event['reason'] == 'motion' for event in started), started
    assert any(event['reason'] == 'stationary' for event in stopped), stopped
    print('Automatic recording skipped a stationary run, recorded motion, '
          'and stopped after the vehicle settled.')
