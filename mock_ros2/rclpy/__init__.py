import socket
import threading
import json
import time
import sys
from .node import Node

_global_client = None
_broker_thread = None
_broker_running = False

# ---------------------------------------------------------------------------
#  Central TCP Pub-Sub Broker (The "DDS" Simulation)
# ---------------------------------------------------------------------------
class ROS2TCPBroker:
    def __init__(self, host=None, port=None):
        import os
        self.host = host or os.environ.get("MOCK_ROS2_IP", "127.0.0.1")
        self.port = int(port or os.environ.get("MOCK_ROS2_PORT", 12121))
        self.clients = []
        self.subs = {}  # topic -> list of client sockets
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

    def start(self):
        global _broker_running
        self.sock.bind((self.host, self.port))
        self.sock.listen(10)
        _broker_running = True
        print(f"[Mock ROS2 Broker] Listening on {self.host}:{self.port}...")
        
        while _broker_running:
            try:
                conn, addr = self.sock.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self.lock:
                    self.clients.append(conn)
                threading.Thread(target=self._client_handler, args=(conn,), daemon=True).start()
            except Exception:
                break

    def _client_handler(self, conn):
        buf = ""
        while _broker_running:
            try:
                data = conn.recv(4096)
                if not data:
                    break
                buf += data.decode("utf-8")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    if not line:
                        continue
                    pkt = json.loads(line)
                    self._process_packet(conn, pkt)
            except Exception:
                break

        # Cleanup client
        with self.lock:
            if conn in self.clients:
                self.clients.remove(conn)
            for topic in list(self.subs.keys()):
                if conn in self.subs[topic]:
                    self.subs[topic].remove(conn)
        try:
            conn.close()
        except Exception:
            pass

    def _process_packet(self, conn, pkt):
        ptype = pkt.get("type")
        topic = pkt.get("topic")
        
        if ptype == "subscribe":
            with self.lock:
                if topic not in self.subs:
                    self.subs[topic] = []
                if conn not in self.subs[topic]:
                    self.subs[topic].append(conn)
                    
        elif ptype == "publish":
            msg_data = pkt.get("msg")
            with self.lock:
                subscribers = self.subs.get(topic, [])[:]
            
            # Broadcast to all subscribers (excluding/including the publisher as needed, 
            # but usually send to all including self for loopback updates)
            out_pkt = json.dumps({"type": "msg", "topic": topic, "msg": msg_data}) + "\n"
            out_bytes = out_pkt.encode("utf-8")
            for sub_conn in subscribers:
                try:
                    sub_conn.sendall(out_bytes)
                except Exception:
                    pass

# ---------------------------------------------------------------------------
#  Mock ROS2 Client Socket Manager
# ---------------------------------------------------------------------------
class ROS2Client:
    def __init__(self, host=None, port=None):
        import os
        self.host = host or os.environ.get("MOCK_ROS2_IP", "127.0.0.1")
        self.port = int(port or os.environ.get("MOCK_ROS2_PORT", 12121))
        self.sock = None
        self.lock = threading.Lock()
        self.running = False
        self.nodes = []
        self.sub_callbacks = {}  # topic -> list of callbacks

    def connect(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.connect((self.host, self.port))
        self.running = True
        threading.Thread(target=self._recv_loop, daemon=True).start()

    def subscribe(self, topic, callback):
        if topic not in self.sub_callbacks:
            self.sub_callbacks[topic] = []
        self.sub_callbacks[topic].append(callback)
        pkt = json.dumps({"type": "subscribe", "topic": topic}) + "\n"
        with self.lock:
            self.sock.sendall(pkt.encode("utf-8"))

    def publish(self, topic, msg_dict):
        pkt = json.dumps({"type": "publish", "topic": topic, "msg": msg_dict}) + "\n"
        with self.lock:
            try:
                self.sock.sendall(pkt.encode("utf-8"))
            except Exception as e:
                print(f"[Mock ROS2 Client Error] Failed to publish on topic {topic}: {e}")

    def _recv_loop(self):
        buf = ""
        while self.running:
            try:
                data = self.sock.recv(4096)
                if not data:
                    break
                buf += data.decode("utf-8")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    if not line:
                        continue
                    pkt = json.loads(line)
                    if pkt.get("type") == "msg":
                        topic = pkt.get("topic")
                        msg_data = pkt.get("msg")
                        callbacks = self.sub_callbacks.get(topic, [])
                        for cb in callbacks:
                            try:
                                cb(msg_data)
                            except Exception as e:
                                print(f"[Mock ROS2 Callback Exception] topic {topic}: {e}")
            except Exception:
                break
        self.running = False

    def close(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass

# ---------------------------------------------------------------------------
#  rclpy Global Interface
# ---------------------------------------------------------------------------
def init(args=None):
    global _global_client, _broker_thread, _broker_running
    if _global_client is not None:
        return _global_client

    # 1. Attempt to connect to existing broker
    client = ROS2Client()
    try:
        client.connect()
        _global_client = client
    except ConnectionRefusedError:
        # 2. Broker not running — start it in this process
        broker = ROS2TCPBroker()
        _broker_thread = threading.Thread(target=broker.start, daemon=True)
        _broker_thread.start()
        
        # Wait a brief moment for socket to bind
        time.sleep(0.2)
        
        # Retry connect
        client.connect()
        _global_client = client

    return _global_client

def shutdown():
    global _global_client, _broker_running
    _broker_running = False
    if _global_client:
        _global_client.close()
        _global_client = None

def spin(node):
    while rclpy_ok():
        time.sleep(0.1)

def rclpy_ok():
    global _global_client
    return _global_client is not None and _global_client.running

# Import Logger, Clock and Node from node module
from .node import MockLogger, MockClock, Node
