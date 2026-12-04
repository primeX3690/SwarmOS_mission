"""Durable detection outbox with retry-on-link-restoration delivery."""

import json
import logging
import os
import tempfile
import threading
import time
import uuid
from urllib.error import URLError
from urllib.request import Request, urlopen


_LOG = logging.getLogger(__name__)


class StoreForwardClient:
    def __init__(self, api_base_url, outbox_path, mode_provider, batch_size=100,
                 interval_s=1.0, timeout_s=5.0, autostart=True):
        if not api_base_url.startswith(('http://', 'https://')):
            raise ValueError('api_base_url must use http or https')
        if not callable(mode_provider):
            raise TypeError('mode_provider must be callable')
        if batch_size < 1 or interval_s <= 0 or timeout_s <= 0:
            raise ValueError('batch_size, interval_s and timeout_s must be positive')
        self.api_base_url = api_base_url.rstrip('/')
        self.outbox_path = os.path.abspath(outbox_path)
        self.mode_provider = mode_provider
        self.batch_size, self.interval_s, self.timeout_s = batch_size, interval_s, timeout_s
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._worker = None
        if autostart:
            self.start()

    @staticmethod
    def _link_active(mode):
        mode = getattr(mode, 'value', mode)
        return str(mode).upper() in ('LINK_ACTIVE', 'ONLINE', 'CONNECTED')

    def record_detection(self, event):
        return self._record(dict(event, event_type='detection'))

    def record_analytics(self, analytics):
        return self._record(dict(analytics, event_type='analytics'))

    def _record(self, event):
        event.setdefault('event_id', uuid.uuid4().hex)
        event.setdefault('timestamp', time.time())
        if not event.get('drone_id'):
            raise ValueError('event requires drone_id')
        encoded = json.dumps(event, sort_keys=True, separators=(',', ':'), allow_nan=False)
        parent = os.path.dirname(self.outbox_path)
        os.makedirs(parent, exist_ok=True)
        with self._lock, open(self.outbox_path, 'a', encoding='utf-8') as stream:
            stream.write(encoded + '\n')
            stream.flush()
            os.fsync(stream.fileno())
        return event['event_id']

    def _read_events(self):
        if not os.path.exists(self.outbox_path):
            return []
        events = []
        with open(self.outbox_path, encoding='utf-8') as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    event = json.loads(line)
                except json.JSONDecodeError as error:
                    raise ValueError(f'invalid outbox JSON on line {line_number}') from error
                if not isinstance(event, dict) or not event.get('event_id'):
                    raise ValueError(f'invalid outbox event on line {line_number}')
                events.append(event)
        return events

    def _post_batch(self, events):
        request = Request(
            self.api_base_url + '/api/detections/batch',
            data=json.dumps({'events': events}, allow_nan=False).encode('utf-8'),
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urlopen(request, timeout=self.timeout_s) as response:
            payload = json.loads(response.read().decode('utf-8'))
        accepted = payload.get('accepted')
        if not isinstance(accepted, list) or not all(isinstance(item, str) for item in accepted):
            raise ValueError('GCS response must include an accepted event-id list')
        return set(accepted)

    def _rewrite(self, events):
        parent = os.path.dirname(self.outbox_path)
        temp_path = None
        try:
            fd, temp_path = tempfile.mkstemp(prefix='outbox-', suffix='.tmp', dir=parent)
            with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                for event in events:
                    stream.write(json.dumps(event, sort_keys=True, separators=(',', ':'), allow_nan=False) + '\n')
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, self.outbox_path)
            temp_path = None
        finally:
            if temp_path and os.path.exists(temp_path):
                os.unlink(temp_path)

    def sync_once(self):
        if not self._link_active(self.mode_provider()):
            return 0
        with self._lock:
            events = self._read_events()
            if not events:
                return 0
            batch = events[:self.batch_size]
            accepted = self._post_batch(batch)
            batch_ids = {event['event_id'] for event in batch}
            unexpected = accepted - batch_ids
            if unexpected:
                raise ValueError(f'GCS acknowledged unknown event ids: {sorted(unexpected)}')
            if accepted:
                remaining = [event for event in events if event['event_id'] not in accepted]
                self._rewrite(remaining)
            return len(accepted)

    def _run(self):
        while not self._stop.is_set():
            try:
                self.sync_once()
            except (OSError, URLError, TimeoutError, ValueError) as error:
                _LOG.warning('GCS store-forward sync deferred: %s', error)
            self._stop.wait(self.interval_s)

    def start(self):
        if self._worker is not None and self._worker.is_alive():
            return
        self._stop.clear()
        self._worker = threading.Thread(target=self._run, name='swarmos-store-forward', daemon=True)
        self._worker.start()

    def close(self, timeout=5.0):
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout)
            if self._worker.is_alive():
                raise TimeoutError('store-forward worker did not stop before timeout')
            self._worker = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
