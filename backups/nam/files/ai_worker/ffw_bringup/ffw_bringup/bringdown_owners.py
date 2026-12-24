"""Identify command owners using ROS graph names and Zenoh process sessions."""
from contextlib import closing
import json
import time
import uuid
from urllib.request import Request, urlopen


def inference_owners(domain, blockers):
    if not blockers:
        return {}
    import zenoh
    config = zenoh.Config()
    config.insert_json5('mode', '"client"')
    config.insert_json5('connect/endpoints', '["tcp/127.0.0.1:7447"]')
    pubs, services = {}, {}
    with zenoh.open(config) as session:
        for reply in session.liveliness().get(f'@ros2_lv/{domain}/**', timeout=2):
            if reply.ok is None:
                raise RuntimeError('Incomplete Zenoh ownership lookup')
            fields = str(reply.ok.key_expr).split('/')
            if len(fields) < 12:
                continue
            zid, kind, ns, node, topic, dtype = (fields[i] for i in (2, 5, 7, 8, 9, 10))
            topic = topic.replace('%', '/')
            owner = ns.replace('%', '/').rstrip('/') + '/' + node
            if kind == 'MP':
                pubs.setdefault((topic, owner), []).append(zid)
            if kind == 'SS' and dtype == 'interfaces::srv::dds_::InferenceCommand_':
                services.setdefault(topic, []).append((zid, owner))
    matches = {}
    for topic, endpoints in services.items():
        parts = topic.split('/')
        if len(parts) != 3 or parts[1] not in ('groot', 'lerobot', 'vitacformer', 'rho') or parts[2] != 'inference_command':
            continue
        if len(endpoints) != 1:
            continue
        zid, node = endpoints[0]
        if node == '/' + parts[1] + '_main_process':
            for key in blockers:
                if pubs.get(key) == [zid]:
                    matches[key] = (topic, zid)
    return matches


def release_inference(domain, blockers, log):
    import websocket
    owners = inference_owners(domain, blockers)
    unknown = sorted(blockers - owners.keys())
    if unknown:
        raise RuntimeError('Unverified command publishers: ' + ', '.join(
            f'{topic} ({node})' for topic, node in unknown))
    for service, zid in sorted(set(owners.values())):
        if service == '/groot/inference_command':
            expected = {key: owner for key, owner in owners.items() if owner == (service, zid)}
            if inference_owners(domain, set(expected)) != expected:
                raise RuntimeError('GR00T command ownership changed before container shutdown')
            log(f'Stopping groot_server through the backend supervisor (Zenoh session {zid})')
            request = Request('http://127.0.0.1:7100/backends/groot/stop', method='POST')
            try:
                with urlopen(request, timeout=30) as response:
                    result = json.load(response)
            except (OSError, ValueError) as exc:
                raise RuntimeError(f'Could not confirm groot_server shutdown: {exc}') from exc
            if result.get('ok') is not True:
                raise RuntimeError(f'groot_server shutdown failed: {result.get("message")}')
            continue
        log(f'Releasing command outputs via {service} (Zenoh session {zid})')
        with closing(websocket.create_connection('ws://127.0.0.1:7090', timeout=5)) as ws:
            for command in (4, 5):  # InferenceCommand.STOP then UNLOAD
                expected = {key for key, owner in owners.items() if owner == (service, zid)}
                if inference_owners(domain, expected) != {key: (service, zid) for key in expected}:
                    raise RuntimeError(f'{service} command ownership changed')
                ident = uuid.uuid4().hex
                ws.send(json.dumps(dict(op='call_service', id=ident, service=service,
                                        args={'command': command})))
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    ws.settimeout(max(.01, deadline-time.monotonic()))
                    reply = json.loads(ws.recv())
                    if reply.get('id') == ident and reply.get('op') == 'service_response':
                        values = reply.get('values')
                        if not reply.get('result') or not isinstance(values, dict) or not values.get('success'):
                            raise RuntimeError(f'{service} command {command} failed: {values}')
                        break
                else:
                    raise RuntimeError(f'{service} command {command} timed out')
