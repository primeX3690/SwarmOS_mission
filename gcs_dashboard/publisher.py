"""Rate-limited local telemetry publisher for the interactive SITL window."""

import json
import logging
import math
import threading
import time
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


_LOG = logging.getLogger(__name__)
_LOCAL_HOSTS = {'127.0.0.1', 'localhost', '::1'}


class TelemetryPublisher:
    def __init__(self, api_base_url, interval_s=1.0, timeout_s=2.0):
        parsed = urlsplit(api_base_url)
        if parsed.scheme != 'http' or parsed.hostname not in _LOCAL_HOSTS:
            raise ValueError('interactive SITL telemetry must target a local HTTP GCS')
        if interval_s <= 0.0 or timeout_s <= 0.0:
            raise ValueError('interval_s and timeout_s must be positive')
        self.api_base_url = api_base_url.rstrip('/')
        self.interval_s = float(interval_s)
        self.timeout_s = float(timeout_s)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest = None
        self._thread = threading.Thread(target=self._run, name='swarmos-gcs-telemetry', daemon=True)
        self._thread.start()

    def submit(self, drones, default_mode='LINK_ACTIVE'):
        if default_mode not in ('LINK_ACTIVE', 'EDGE_AUTONOMOUS'):
            raise ValueError('default_mode must be LINK_ACTIVE or EDGE_AUTONOMOUS')
        snapshot = []
        for drone in drones:
            if getattr(drone, 'state', None) == 'destroyed':
                continue
            mode = getattr(drone, 'autonomy_mode', default_mode)
            attitude = getattr(drone, 'attitude', (0.0, 0.0, 0.0))
            snapshot.append({
                'drone_id': str(drone.id),
                'x': float(drone.position.x),
                'z': float(drone.position.z),
                'battery': float(drone.battery),
                'mode': mode if mode in ('LINK_ACTIVE', 'EDGE_AUTONOMOUS') else default_mode,
                'state': str(getattr(drone, 'state', 'unknown')),
                'roll': math.degrees(float(attitude[0])),
                'pitch': math.degrees(float(attitude[1])),
                'yaw': math.degrees(float(attitude[2])),
                'timestamp': time.time(),
            })
        encoded = json.dumps({'drones': snapshot}, allow_nan=False).encode('utf-8')
        with self._lock:
            self._latest = encoded

    def _run(self):
        while not self._stop.wait(self.interval_s):
            with self._lock:
                payload = self._latest
            if payload is None:
                continue
            request = Request(
                self.api_base_url + '/api/telemetry/batch',
                data=payload,
                headers={'Content-Type': 'application/json'},
                method='POST',
            )
            try:
                with urlopen(request, timeout=self.timeout_s) as response:
                    accepted = json.loads(response.read().decode('utf-8')).get('accepted')
                expected = len(json.loads(payload)['drones'])
                if accepted != expected:
                    raise ValueError(f'GCS accepted {accepted} of {expected} telemetry records')
            except (OSError, URLError, TimeoutError, ValueError) as error:
                _LOG.warning('Interactive SITL telemetry publish deferred: %s', error)

    def close(self, timeout=3.0):
        self._stop.set()
        self._thread.join(timeout)
        if self._thread.is_alive():
            raise TimeoutError('telemetry publisher did not stop before timeout')
