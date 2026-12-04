import json
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT)

from ops.store_forward import StoreForwardClient


class FakeStoreForward(StoreForwardClient):
    def __init__(self, *args, **kwargs):
        self.sent = []
        super().__init__(*args, autostart=False, **kwargs)

    def _post_batch(self, events):
        self.sent.extend(events)
        return {event['event_id'] for event in events}


def test_events_stay_durable_offline_and_sync_after_link_returns(tmp_path):
    mode = {'value': 'EDGE_AUTONOMOUS'}
    client = FakeStoreForward(
        'http://gcs.local',
        tmp_path / 'outbox.jsonl',
        lambda: mode['value'],
        batch_size=10,
    )
    event_id = client.record_detection({'drone_id': 'D1', 'label': 'crack'})
    assert client.sync_once() == 0
    assert len(client._read_events()) == 1
    mode['value'] = 'LINK_ACTIVE'
    assert client.sync_once() == 1
    assert client.sent[0]['event_id'] == event_id
    assert client._read_events() == []


def test_unacknowledged_events_remain_in_outbox(tmp_path):
    client = FakeStoreForward(
        'http://gcs.local',
        tmp_path / 'outbox.jsonl',
        lambda: 'LINK_ACTIVE',
    )
    event_id = client.record_analytics({'drone_id': 'D2', 'summary': {'detections': 4}})
    client._post_batch = lambda events: set()
    assert client.sync_once() == 0
    with open(client.outbox_path, encoding='utf-8') as stream:
        assert json.loads(stream.readline())['event_id'] == event_id
