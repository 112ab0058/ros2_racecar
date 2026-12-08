"""Shared test helpers and fake OpenAI/Ollama HTTP server for r550_vlm tests."""

from collections.abc import Callable, Iterable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import time

import rclpy
from rclpy.node import Node


def find_free_port() -> int:
    """Bind an ephemeral localhost TCP port and return its port number."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return int(sock.getsockname()[1])


def spin_until(
    nodes: Node | Iterable[Node],
    predicate: Callable[[], bool],
    timeout_sec: float = 5.0,
    poll_sec: float = 0.05,
) -> bool:
    """Spin one or more ROS 2 nodes until predicate returns True or timeout expires."""
    node_list = [nodes] if isinstance(nodes, Node) else list(nodes)
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        for node in node_list:
            rclpy.spin_once(node, timeout_sec=poll_sec)
        if predicate():
            return True
    return predicate()


class FakeOpenAIServer:
    """Thread-safe fake OpenAI /v1/chat/completions and Ollama /api/generate server."""

    def __init__(self, response_text: str = 'Test scene.') -> None:
        self._lock = threading.Lock()
        self._default_response_text = response_text
        self.requests: list[dict] = []
        self.request_paths: list[str] = []
        self.unload_requests: list[dict] = []
        self.unload_paths: list[str] = []
        self.active_requests = 0
        self.max_concurrent_requests = 0
        self.status_code = 200
        self.unload_status_code = 200
        self.response_text = response_text
        self.delay_sec = 0.0
        self.malformed_body = False
        self.request_received = threading.Event()
        self.in_flight_started = threading.Event()
        self.unload_received = threading.Event()
        self.release_in_flight = threading.Event()
        self.release_in_flight.set()
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self.port = 0

    def start(self) -> int:
        """Start the background HTTP server and return its bound port."""
        parent = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):  # noqa: A002
                return

            def _send_json(self, status_code: int, payload: dict) -> None:
                body = json.dumps(payload).encode('utf-8')
                self.send_response(status_code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):  # noqa: N802
                length = int(self.headers.get('Content-Length', '0'))
                raw_body = self.rfile.read(length)

                if self.path.endswith('/api/generate'):
                    payload = json.loads(raw_body.decode('utf-8'))
                    with parent._lock:
                        parent.unload_requests.append(payload)
                        parent.unload_paths.append(self.path)
                        unload_status = parent.unload_status_code
                    parent.unload_received.set()
                    if unload_status != 200:
                        self._send_json(
                            unload_status,
                            {'error': 'simulated unload failure'},
                        )
                        return
                    self._send_json(
                        200,
                        {'model': payload.get('model', ''), 'done': True},
                    )
                    return

                if not self.path.endswith('/v1/chat/completions'):
                    self.send_response(404)
                    self.end_headers()
                    return

                payload = json.loads(raw_body.decode('utf-8'))

                with parent._lock:
                    parent.requests.append(payload)
                    parent.request_paths.append(self.path)
                    parent.active_requests += 1
                    if parent.active_requests > parent.max_concurrent_requests:
                        parent.max_concurrent_requests = parent.active_requests
                    delay = parent.delay_sec
                    status = parent.status_code
                    text = parent.response_text
                    malformed = parent.malformed_body
                parent.in_flight_started.set()
                parent.request_received.set()

                try:
                    parent.release_in_flight.wait(timeout=5.0)
                    if delay > 0:
                        time.sleep(delay)

                    if malformed:
                        body = b'not-valid-json'
                        self.send_response(200)
                        self.send_header('Content-Type', 'application/json')
                        self.send_header('Content-Length', str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                        return

                    if status != 200:
                        self._send_json(
                            status,
                            {'error': {'message': 'simulated failure'}},
                        )
                        return

                    resp = {
                        'id': 'chatcmpl-test',
                        'object': 'chat.completion',
                        'created': int(time.time()),
                        'model': payload.get('model', 'qwen3-vl:2b-instruct-q8_0'),
                        'choices': [
                            {
                                'index': 0,
                                'message': {'role': 'assistant', 'content': text},
                                'finish_reason': 'stop',
                            }
                        ],
                    }
                    self._send_json(200, resp)
                except BrokenPipeError:
                    pass
                finally:
                    with parent._lock:
                        parent.active_requests -= 1

        self._server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.port = self._server.server_address[1]
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        return self.port

    def reset(
        self,
        *,
        status_code: int = 200,
        unload_status_code: int = 200,
        response_text: str | None = None,
        delay_sec: float = 0.0,
        malformed_body: bool = False,
    ) -> None:
        """Reset recorded requests and configure simulated response behavior."""
        with self._lock:
            self.requests.clear()
            self.request_paths.clear()
            self.unload_requests.clear()
            self.unload_paths.clear()
            self.max_concurrent_requests = 0
            self.status_code = status_code
            self.unload_status_code = unload_status_code
            self.response_text = (
                self._default_response_text if response_text is None else response_text
            )
            self.delay_sec = delay_sec
            self.malformed_body = malformed_body
            self.request_received.clear()
            self.in_flight_started.clear()
            self.unload_received.clear()
            self.release_in_flight.set()

    def stop(self) -> None:
        """Shut down the fake HTTP server cleanly."""
        self.release_in_flight.set()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
