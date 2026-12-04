"""FastAPI telemetry and detection relay for the standalone GCS dashboard."""

import argparse
import asyncio
import json
import os
import sqlite3
import time
import uuid
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles


_STATIC = Path(__file__).with_name('static')
_MODE_VALUES = {'LINK_ACTIVE', 'EDGE_AUTONOMOUS'}
_MAX_TELEMETRY_BATCH = 1000
_MAX_DETECTION_BATCH = 500
_MAX_EVENT_BYTES = 2_000_000


def _load_manifest(path):
    with open(path, encoding='utf-8') as stream:
        manifest = json.load(stream)
    if not isinstance(manifest, dict):
        raise ValueError('active swarm manifest must be a JSON object')
    if manifest.get('schema_version') != 1:
        raise ValueError('unsupported swarm manifest schema_version')
    if manifest.get('mode') not in ('CIVILIAN', 'DEFENCE'):
        raise ValueError('manifest mode must be CIVILIAN or DEFENCE')
    if not isinstance(manifest.get('sector'), str) or not manifest['sector']:
        raise ValueError('manifest requires a sector')
    actions = manifest.get('actions')
    if not isinstance(actions, list) or len(actions) != 3 or not all(isinstance(a, str) and a for a in actions):
        raise ValueError('manifest must define exactly three non-empty sector actions')
    return manifest


class DetectionStore:
    def __init__(self, path):
        self.path = os.path.abspath(path)
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        self._lock = asyncio.Lock()
        self._db = sqlite3.connect(self.path, check_same_thread=False)
        self._db.execute('PRAGMA journal_mode=WAL')
        self._db.execute(
            'CREATE TABLE IF NOT EXISTS events ('
            'event_id TEXT PRIMARY KEY, received_at REAL NOT NULL, event_type TEXT NOT NULL, payload TEXT NOT NULL)'
        )
        self._db.commit()

    async def save(self, events):
        inserted = []
        accepted = []
        async with self._lock:
            with self._db:
                for event in events:
                    event_id = str(event['event_id'])
                    payload = json.dumps(event, sort_keys=True, separators=(',', ':'), allow_nan=False)
                    if len(payload.encode('utf-8')) > _MAX_EVENT_BYTES:
                        raise HTTPException(status_code=413, detail=f'event {event_id} exceeds the size limit')
                    cursor = self._db.execute(
                        'INSERT OR IGNORE INTO events(event_id, received_at, event_type, payload) VALUES(?, ?, ?, ?)',
                        (event_id, time.time(), str(event.get('event_type', 'detection')), payload),
                    )
                    accepted.append(event_id)
                    if cursor.rowcount:
                        inserted.append(event)
        return accepted, inserted

    async def recent(self, limit=100):
        async with self._lock:
            rows = self._db.execute(
                'SELECT payload FROM events ORDER BY received_at DESC LIMIT ?', (int(limit),)
            ).fetchall()
        return [json.loads(row[0]) for row in rows]


def _telemetry(payload):
    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail='telemetry must be a JSON object')
    drone_id = payload.get('drone_id', payload.get('id'))
    if not isinstance(drone_id, (str, int)) or not str(drone_id):
        raise HTTPException(status_code=400, detail='telemetry requires drone_id')
    try:
        x, z = float(payload['x']), float(payload['z'])
        battery = float(payload['battery'])
        roll, pitch, yaw = (
            float(payload.get(axis, 0.0)) for axis in ('roll', 'pitch', 'yaw')
        )
    except (KeyError, TypeError, ValueError) as error:
        raise HTTPException(status_code=400, detail='telemetry requires numeric x, z, battery and attitude') from error
    if not all(map(lambda value: value == value and abs(value) != float('inf'),
                   (x, z, battery, roll, pitch, yaw))):
        raise HTTPException(status_code=400, detail='telemetry values must be finite')
    if not 0 <= battery <= 100:
        raise HTTPException(status_code=400, detail='battery must be between 0 and 100')
    mode = str(payload.get('mode', 'EDGE_AUTONOMOUS')).upper()
    if mode not in _MODE_VALUES:
        raise HTTPException(status_code=400, detail='mode must be LINK_ACTIVE or EDGE_AUTONOMOUS')
    normalized = dict(payload)
    normalized.update({
        'drone_id': str(drone_id),
        'x': x,
        'z': z,
        'battery': battery,
        'roll': roll,
        'pitch': pitch,
        'yaw': yaw,
        'mode': mode,
        'timestamp': payload.get('timestamp') or time.time(),
    })
    return normalized


def create_app(manifest_path=None, data_path=None):
    manifest_path = os.path.abspath(
        manifest_path or os.environ.get('SWARMOS_MANIFEST') or Path(__file__).with_name('manifest.json')
    )
    manifest = _load_manifest(manifest_path)
    if data_path is None:
        data_path = os.environ.get('SWARMOS_GCS_DB') or os.path.join(os.path.dirname(manifest_path), 'data', 'gcs.sqlite3')

    app = FastAPI(title='SwarmOS GCS', version='1.0')
    app.state.manifest = manifest
    app.state.telemetry = {}
    app.state.clients = set()
    app.state.actions = []
    app.state.store = DetectionStore(data_path)
    app.mount('/static', StaticFiles(directory=str(_STATIC)), name='static')

    async def broadcast(message):
        stale = []
        for client in tuple(app.state.clients):
            try:
                await client.send_json(message)
            except (WebSocketDisconnect, RuntimeError):
                stale.append(client)
        for client in stale:
            app.state.clients.discard(client)

    @app.get('/')
    async def index():
        return FileResponse(_STATIC / 'index.html')

    @app.get('/api/manifest')
    async def get_manifest():
        return app.state.manifest

    @app.get('/api/state')
    async def get_state():
        return {
            'manifest': app.state.manifest,
            'drones': list(app.state.telemetry.values()),
            'detections': await app.state.store.recent(100),
        }

    @app.post('/api/telemetry')
    async def ingest_telemetry(payload: dict):
        drone = _telemetry(payload)
        app.state.telemetry[drone['drone_id']] = drone
        await broadcast({'type': 'telemetry', 'drone': drone})
        return {'accepted': True, 'drone_id': drone['drone_id']}

    @app.post('/api/telemetry/batch')
    async def ingest_telemetry_batch(payload: dict):
        drones = payload.get('drones') if isinstance(payload, dict) else None
        if not isinstance(drones, list) or len(drones) > _MAX_TELEMETRY_BATCH:
            raise HTTPException(status_code=400, detail='drones must be a list of at most 1000 entries')
        normalized = [_telemetry(item) for item in drones]
        for drone in normalized:
            app.state.telemetry[drone['drone_id']] = drone
        if normalized:
            await broadcast({'type': 'telemetry_batch', 'drones': normalized})
        return {'accepted': len(normalized)}

    @app.post('/api/detections/batch')
    async def ingest_detections(payload: dict):
        events = payload.get('events') if isinstance(payload, dict) else None
        if not isinstance(events, list) or len(events) > _MAX_DETECTION_BATCH:
            raise HTTPException(status_code=400, detail='events must be a list of at most 500 entries')
        normalized = []
        seen = set()
        for event in events:
            if not isinstance(event, dict) or not event.get('event_id') or not event.get('drone_id'):
                raise HTTPException(status_code=400, detail='each event requires event_id and drone_id')
            event = dict(event)
            event['event_id'] = str(event['event_id'])
            if event['event_id'] not in seen:
                normalized.append(event)
                seen.add(event['event_id'])
        accepted, inserted = await app.state.store.save(normalized)
        for event in inserted:
            await broadcast({'type': 'detection', 'event': event})
        return {'accepted': accepted}

    @app.post('/api/actions/{action_number}')
    async def request_sector_action(action_number: int):
        actions = app.state.manifest['actions']
        if action_number not in (1, 2, 3):
            raise HTTPException(status_code=404, detail='sector action must be 1, 2 or 3')
        event = {
            'type': 'action_requested',
            'request_id': uuid.uuid4().hex,
            'action_number': action_number,
            'label': actions[action_number - 1],
            'sector': app.state.manifest['sector'],
            'requires_operator_review': True,
            'timestamp': time.time(),
        }
        app.state.actions.append(event)
        app.state.actions = app.state.actions[-100:]
        await broadcast(event)
        return event

    @app.websocket('/ws')
    async def websocket_endpoint(websocket: WebSocket):
        await websocket.accept()
        app.state.clients.add(websocket)
        await websocket.send_json({
            'type': 'snapshot',
            'manifest': app.state.manifest,
            'drones': list(app.state.telemetry.values()),
            'detections': await app.state.store.recent(100),
        })
        try:
            while True:
                await websocket.receive_text()
        except WebSocketDisconnect:
            app.state.clients.discard(websocket)

    return app


def main():
    parser = argparse.ArgumentParser(description='Run the sector-configured SwarmOS GCS')
    parser.add_argument('--manifest', help='active swarm manifest JSON')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--data', help='SQLite file for durable detections and analytics')
    args = parser.parse_args()

    import uvicorn

    uvicorn.run(create_app(args.manifest, args.data), host=args.host, port=args.port)


if __name__ == '__main__':
    main()
