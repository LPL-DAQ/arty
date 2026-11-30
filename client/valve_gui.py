# /// script
# requires-python = ">=3.8"
# dependencies = [
#     "protobuf",
#     "rich",
# ]
# ///
"""Clover valve GUI: the P&ID drawing with live valve state and click-to-actuate.

Three ways to start it:
  * From the client:      python client-new.py   then type  gui
  * Standalone:           uv run valve_gui.py [--host 169.254.99.99]
  * Try it without a board: uv run valve_gui.py --sim

It opens http://127.0.0.1:8765 in your browser. It talks to the board exactly like `vlvseq` does
(named_sequences.exchange over the TCP command port) and reads the same valve_map.json.
"""
import argparse
import json
import re
import socket
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
GUI_DIR = HERE / 'gui'
LAYOUT_PATH = GUI_DIR / 'valve_layout.json'
SVG_PATH = GUI_DIR / 'Ranger_1_P_ID.svg'
INDEX_PATH = GUI_DIR / 'index.html'
DEFAULT_HOST, DEFAULT_PORT = '169.254.99.99', 19690   # same as client-new.py


def valve_map_path():
    """Same file the client uses (app_paths.VALVE_MAP_PATH), with fallbacks for standalone use."""
    try:
        from app_paths import VALVE_MAP_PATH
        return Path(VALVE_MAP_PATH)
    except Exception:
        pass
    for p in (HERE / 'valve_map.json', HERE.parent / 'clover/src/sequencing/valve_map.json'):
        if p.exists():
            return p
    return HERE / 'valve_map.json'


class CommandError(Exception):
    """A command was refused (blocked, rejected, unsupported). The connection is still fine."""


# --------------------------------------------------------------------------- real board
class ValveBoard:
    """Polls `sequence status` and sends manual valve commands over an existing TCP connection.

    Mirrors ValveSequenceMode in valve_sequence_cli.py: one lock around every request/reply,
    3 s timeout, and no retries after a transport failure (framing is then uncertain).
    """

    def __init__(self, connection, client_commands=None, poll_interval=0.25):
        self.connection = connection
        self.client_commands = client_commands if client_commands is not None else {}
        self.poll_interval = poll_interval
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.thread = None
        self.info = None
        self.broken = False
        self.message = None

    # -- lifecycle
    def start(self):
        self.poll_once()
        self.thread = threading.Thread(target=self._loop, daemon=True, name='valve-gui-poll')
        self.thread.start()

    def stop(self):
        """Join the poller so the caller (the client's CMD prompt) owns the socket again."""
        self.stop_event.set()
        if self.thread:
            self.thread.join()

    def _loop(self):
        while not self.stop_event.wait(self.poll_interval):
            if not self.poll_once():
                break

    # -- board I/O
    def _exchange(self, request):
        import named_sequences
        with self.lock:
            if self.broken:
                raise ConnectionError('Connection unavailable. Restart the client.')
            previous = self.connection.gettimeout()
            try:
                self.connection.settimeout(3)
                info = named_sequences.exchange(self.connection, request)
            except named_sequences.RequestRejected as exc:
                raise CommandError(str(exc))
            except Exception as exc:
                # Same policy as vlvseq: discard the connection rather than risk a mismatched reply.
                self.broken = True
                self.message = f'Connection failed: {exc}. Restart the client; no command was retried.'
                try:
                    self.connection.close()
                except OSError:
                    pass
                raise ConnectionError(self.message)
            finally:
                if not self.broken:
                    self.connection.settimeout(previous)
            self.info = info
            return info

    def poll_once(self):
        import named_sequences
        try:
            self._exchange(named_sequences.make_request('sequence status'))
            self.message = None
            return True
        except CommandError as exc:
            self.message = f'Status rejected: {exc}'   # e.g. firmware without readback
            return True
        except ConnectionError:
            return False

    def set_valve(self, channel, powered):
        import clover_pb2
        with self.lock:
            info = self.info
            if info is not None and info.state in ('running', 'aborting'):
                raise CommandError('MANUAL CONTROL BLOCKED: a sequence is running. Wait or abort it.')
            if info is not None and not info.HasField('manual_override_channels'):
                raise CommandError('Firmware lacks manual override support; rebuild and flash first.')
            request = clover_pb2.Request()
            request.manual_valve.channel = channel
            request.manual_valve.powered = bool(powered)
            self._exchange(request)
            self.client_commands[channel] = bool(powered)

    def abort(self):
        import named_sequences
        self._exchange(named_sequences.make_request('sequence abort'))

    def valve_map(self):
        return json.loads(valve_map_path().read_text())

    def snapshot(self):
        with self.lock:
            info, broken, message = self.info, self.broken, self.message
        if info is None:
            return {'connected': False, 'message': message or 'Waiting for board status…'}

        def field(name):
            return getattr(info, name) if info.HasField(name) else None
        return {
            'connected': not broken, 'message': message,
            'powered': field('powered_channels'), 'known': field('known_channels'),
            'manual': field('manual_override_channels'), 'sequence': field('sequence_requested_channels'),
            'seq': {'state': info.state, 'name': info.name, 'step': info.step,
                    'total_steps': info.total_steps, 'comment': info.comment, 'error': info.error},
        }


# --------------------------------------------------------------------------- fake board
class SimBoard:
    """Fake board for trying the GUI with no hardware (and no clover_pb2)."""

    def __init__(self):
        self.powered = 0
        self.manual = 0
        self.state = 'ready'
        self.lock = threading.Lock()

    def start(self):
        pass

    def stop(self):
        pass

    def valve_map(self):
        names = [v['name'] for v in json.loads(LAYOUT_PATH.read_text())['valves']
                 if v['name'].split('-')[0] in ('SV', 'PBV', 'SVR')]
        return {n.replace('-', ''): i for i, n in enumerate(names)}

    def snapshot(self):
        with self.lock:
            return {'connected': True, 'message': None, 'powered': self.powered, 'known': (1 << 32) - 1,
                    'manual': self.manual, 'sequence': 0,
                    'seq': {'state': self.state, 'name': '', 'step': 0, 'total_steps': 0, 'comment': '', 'error': 0}}

    def set_valve(self, channel, powered):
        def apply():  # the real board answers a moment later
            with self.lock:
                bit = 1 << channel
                self.powered = (self.powered | bit) if powered else (self.powered & ~bit)
                self.manual |= bit
        threading.Timer(0.4, apply).start()

    def abort(self):
        with self.lock:
            self.powered = self.manual = 0

    def telemetry(self):
        """Fake PT readings that drift, so the diagram has something to show."""
        import math
        t = time.time()
        names = [s['name'].replace('-', '').lower() for s in json.loads(LAYOUT_PATH.read_text()).get('sensors', [])]
        names += ['pt005', 'pt006', 'pt103', 'pt203']   # PTs the client knows that are not on the diagram
        out = {n: 300 + 40 * i + 25 * math.sin(t / 2 + i) for i, n in enumerate(names)}
        for i, n in enumerate(['tc002', 'tc102', 'tc102_5', 'tcf401', 'tco401']):
            out[n] = 20 + 5 * i + 2 * math.sin(t / 3 + i)
        out['battery_voltage'] = 24.0 + 0.1 * math.sin(t)
        return out, 0.0, {'seq': int(t * 5), 'state': 'STATE_IDLE'}


# --------------------------------------------------------------------------- sensor readings
def read_sensors(pkt):
    """{'pt001': psi, 'tc102': degC, 'battery_voltage': V, ...} for every PT, TC and voltage field the firmware wrote."""
    sensors = pkt.analog_sensors
    out = {}
    for fd in sensors.DESCRIPTOR.fields:
        name = fd.name.lower()
        if not name.startswith(('pt', 'tc')) and name != 'battery_voltage':
            continue
        try:
            if not sensors.HasField(fd.name):   # field absent = the firmware did not write it
                continue
        except ValueError:                      # plain (non-optional) field: always present
            pass
        try:
            out[name] = float(getattr(sensors, fd.name))
        except (TypeError, ValueError):
            pass
    return out


def packet_sensors(getter):
    """Wrap getter() -> (latest DataPacket or None, time it arrived) into
    read() -> (sensor dict, age in s, {'seq': packet sequence number, 'state': system state})."""
    def read():
        pkt, received = getter()
        if pkt is None:
            return {}, None, {}
        meta = {'seq': int(pkt.sequence_number)}
        try:
            import clover_pb2
            meta['state'] = clover_pb2.SystemState.Name(pkt.state)
        except Exception:
            pass
        return read_sensors(pkt), (time.time() - received if received else None), meta
    return read


class TelemetryListener:
    """Standalone mode only: receives the UDP DataPacket stream itself (the client does this when you use `gui`)."""

    def __init__(self, host='0.0.0.0', port=19691):
        self.host, self.port = host, port
        self.sock = None
        self.packet = None
        self.received = 0.0
        self.lock = threading.Lock()
        self.stop_event = threading.Event()

    def start(self):
        import clover_pb2
        self.pb = clover_pb2
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.host, self.port))
        self.sock.settimeout(1)
        threading.Thread(target=self._loop, daemon=True, name='valve-gui-telemetry').start()

    def _loop(self):
        while not self.stop_event.is_set():
            try:
                data, _ = self.sock.recvfrom(4096)
                packet = self.pb.DataPacket()
                packet.ParseFromString(data)
            except socket.timeout:
                continue
            except OSError:
                break
            except Exception:
                continue   # a bad datagram must not stop the listener
            with self.lock:
                self.packet, self.received = packet, time.time()

    def latest(self):
        with self.lock:
            return self.packet, self.received

    def stop(self):
        self.stop_event.set()
        if self.sock:
            self.sock.close()


def subscribe_data_stream(connection):
    """Ask the board to start sending telemetry to this machine (same request the client sends at startup)."""
    import clover_pb2
    from google.protobuf.internal.encoder import _VarintBytes
    request = clover_pb2.Request()
    request.subscribe_data_stream.SetInParent()
    raw = request.SerializeToString()
    connection.settimeout(3)
    connection.sendall(_VarintBytes(len(raw)) + raw)
    length = shift = 0
    while True:
        b = connection.recv(1)
        if not b:
            raise ConnectionError('Connection closed while reading response length')
        length |= (b[0] & 0x7F) << shift
        if not b[0] & 0x80:
            break
        shift += 7
    data = b''
    while len(data) < length:
        chunk = connection.recv(length - len(data))
        if not chunk:
            raise ConnectionError('Connection closed while reading response body')
        data += chunk
    response = clover_pb2.Response()
    response.ParseFromString(data)
    if response.HasField('err'):
        raise CommandError(response.err)
    connection.settimeout(None)


# --------------------------------------------------------------------------- GUI server
def norm(s):
    """SV-001, sv001 and SV_001 all match."""
    return re.sub(r'[^A-Z0-9]', '', s.upper())


class App:
    def __init__(self, board, telemetry=None):
        self.board = board
        self.telemetry = telemetry or getattr(board, 'telemetry', None)

    def layout(self):
        return json.loads(LAYOUT_PATH.read_text())

    def state(self):
        snap = self.board.snapshot()
        try:
            vmap, map_error = self.board.valve_map(), None
        except (OSError, ValueError) as exc:
            vmap, map_error = {}, f'Valve map unavailable ({exc})'
        by_norm = {norm(k): (k, v) for k, v in vmap.items()}
        used, out = set(), []
        for e in self.layout()['valves']:
            key = norm(e['name'])
            used.add(key)
            out.append(self._valve(e['name'], by_norm.get(key, (None, None))[1], e.get('normally'), snap, True))
        for key, (name, ch) in by_norm.items():
            if key not in used:
                out.append(self._valve(name, ch, None, snap, False))
        sensors, age, meta, note = {}, None, {}, None
        if self.telemetry is None:
            note = 'No telemetry source: start without --no-data, or use the gui command inside client-new.py.'
        else:
            try:
                result = self.telemetry()
                sensors, age = result[0], result[1]
                meta = result[2] if len(result) > 2 else {}
                if age is None:
                    note = 'Waiting for telemetry... (none received yet).'
            except Exception as exc:
                note = f'Telemetry error: {exc}'
        return {'connected': snap['connected'], 'message': snap.get('message') or map_error,
                'seq': snap.get('seq'), 'time': time.time(), 'valves': out,
                'sensors': sensors, 'sensor_age': age, 'sensor_meta': meta, 'sensor_note': note}

    @staticmethod
    def _valve(name, ch, normally, snap, on_diagram):
        ch = ch if type(ch) is int and 0 <= ch < 32 else None
        v = {'name': name, 'channel': ch, 'normally': normally, 'mapped': ch is not None,
             'on_diagram': on_diagram, 'powered': None, 'open': None, 'control': 'UNKNOWN'}
        if ch is None or not snap['connected']:
            return v
        bit = 1 << ch
        if snap.get('powered') is not None and snap.get('known') is not None and snap['known'] & bit:
            v['powered'] = bool(snap['powered'] & bit)
            if normally in ('NC', 'NO'):
                v['open'] = v['powered'] == (normally == 'NC')
        man, seq = snap.get('manual'), snap.get('sequence')
        if man is not None and man & bit:
            v['control'] = 'MANUAL'
        elif seq is not None and seq & bit:
            v['control'] = 'SEQUENCE'
        elif man is not None and seq is not None:
            v['control'] = '—'
        return v

    def actuate(self, name, powered):
        ch = next((v['channel'] for v in self.state()['valves']
                   if v['name'] == name and v['channel'] is not None), None)
        if ch is None:
            raise CommandError(f'{name} has no channel in the valve map')
        self.board.set_valve(ch, bool(powered))


def make_handler(app):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self.send(200, INDEX_PATH.read_bytes(), 'text/html; charset=utf-8')
            elif self.path == '/diagram.svg':
                self.send(200, SVG_PATH.read_bytes(), 'image/svg+xml')
            elif self.path == '/api/layout':
                self.send(200, app.layout())
            elif self.path == '/api/state':
                self.send(200, app.state())
            else:
                self.send(404, {'error': 'not found'})

        def do_POST(self):
            # The custom header stops other websites from posting to this local server.
            if self.headers.get('X-Clover-GUI') != '1':
                return self.send(403, {'ok': False, 'error': 'forbidden'})
            try:
                body = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or b'{}')
                if self.path == '/api/actuate':
                    app.actuate(body['name'], body['powered'])
                elif self.path == '/api/abort':
                    app.board.abort()
                elif self.path == '/api/layout':
                    LAYOUT_PATH.write_text(json.dumps(body, indent=2) + '\n')
                else:
                    return self.send(404, {'ok': False, 'error': 'not found'})
                self.send(200, {'ok': True})
            except Exception as exc:
                self.send(500, {'ok': False, 'error': str(exc)})
    return Handler


def serve(board, port=8765, open_browser=True, say=print, telemetry=None):
    """Serve the GUI until Ctrl+C. Returns after the board poller has stopped."""
    try:
        httpd = ThreadingHTTPServer(('127.0.0.1', port), make_handler(App(board, telemetry)))
    except OSError as exc:
        say(f'Cannot start the valve GUI on port {port}: {exc}')
        board.stop()
        return
    url = f'http://127.0.0.1:{port}'
    say(f'Valve GUI running at {url}  —  press Ctrl+C here to close it.')
    if open_browser:
        threading.Timer(0.5, webbrowser.open, (url,)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        board.stop()


def run_gui(connection, console, client_commands=None, port=8765, telemetry=None):
    """Entry point used by client-new.py: reuse the client's existing board connection.

    telemetry: optional function returning (latest DataPacket or None, time it arrived); used for the PT readings.
    """
    board = ValveBoard(connection, client_commands)
    board.start()
    serve(board, port, say=lambda m: console.print(m, markup=False),
          telemetry=packet_sensors(telemetry) if telemetry else None)
    console.print('Returned to CMD. Closing the GUI does not stop a running sequence.', style='dim')


def main():
    ap = argparse.ArgumentParser(description='Clover valve GUI')
    ap.add_argument('--sim', action='store_true', help='use a fake board')
    ap.add_argument('--host', default=DEFAULT_HOST, help='board IPv4 address')
    ap.add_argument('--board-port', type=int, default=DEFAULT_PORT, help='board TCP command port')
    ap.add_argument('--port', type=int, default=8765, help='port for the GUI web page')
    ap.add_argument('--no-browser', action='store_true')
    ap.add_argument('--no-data', action='store_true',
                    help='do not receive telemetry (use if another client already holds the telemetry slot)')
    ap.add_argument('--data-port', type=int, default=19691, help='UDP port for telemetry')
    args = ap.parse_args()
    telemetry = listener = None
    if args.sim:
        board = SimBoard()
    else:
        try:
            conn = socket.create_connection((args.host, args.board_port), timeout=5)
        except OSError as exc:
            ap.exit(1, f'Cannot connect to {args.host}:{args.board_port}: {exc}\n'
                       '(The board accepts two connections in total; close other clients.)\n')
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        conn.settimeout(None)
        board = ValveBoard(conn)
        if not args.no_data:
            # Same order as the client: bind the UDP port, then ask the board to send telemetry to us.
            listener = TelemetryListener(port=args.data_port)
            try:
                listener.start()
                subscribe_data_stream(conn)
                telemetry = packet_sensors(listener.latest)
                print(f'Receiving telemetry on UDP {args.data_port} (PT/TC readings will update live).')
            except Exception as exc:
                listener.stop()
                print(f'No telemetry: {exc}\n'
                      '(Another client may hold the board\'s telemetry slot or UDP port. Use the gui command inside '
                      'that client instead, or start this with --no-data.)')
    board.start()
    try:
        serve(board, args.port, open_browser=not args.no_browser, telemetry=telemetry)
    finally:
        if listener is not None:
            listener.stop()


if __name__ == '__main__':
    main()
