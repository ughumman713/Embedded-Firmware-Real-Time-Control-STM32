import threading
import time
import sys

# We will import rclpy dynamically within functions to avoid circular imports.

class Publisher:
    def __init__(self, topic, msg_type):
        self.topic = topic
        self.msg_type = msg_type

    def publish(self, msg):
        # Convert message to dictionary for JSON transmission
        if hasattr(msg, "to_dict"):
            d = msg.to_dict()
        else:
            d = {"data": str(msg)}
        
        import rclpy
        if rclpy._global_client:
            rclpy._global_client.publish(self.topic, d)

class Subscription:
    def __init__(self, topic, msg_type, callback):
        self.topic = topic
        self.msg_type = msg_type
        self.callback = callback

    def handle_raw_message(self, msg_dict):
        # Deserialize dict back to msg_type class
        if hasattr(self.msg_type, "from_dict"):
            msg = self.msg_type.from_dict(msg_dict)
        else:
            # Fallback
            msg = self.msg_type()
            if hasattr(msg, "data") and "data" in msg_dict:
                msg.data = msg_dict["data"]
        
        self.callback(msg)

class MockLogger:
    def __init__(self, name):
        self.name = name

    def info(self, msg):
        print(f"[INFO] [{self.name}]: {msg}", flush=True)

    def warn(self, msg):
        print(f"[WARN] [{self.name}]: {msg}", flush=True)

    def warning(self, msg):
        self.warn(msg)

    def error(self, msg):
        print(f"[ERROR] [{self.name}]: {msg}", flush=True)

    def debug(self, msg):
        print(f"[DEBUG] [{self.name}]: {msg}", flush=True)

class MockClock:
    class Stamp:
        def __init__(self, sec, nanosec):
            self.sec = sec
            self.nanosec = nanosec
        def to_msg(self):
            return self

    def now(self):
        t = time.time()
        sec = int(t)
        nanosec = int((t - sec) * 1e9)
        return self.Stamp(sec, nanosec)

class Node:
    def __init__(self, node_name):
        self.node_name = node_name
        self.logger = MockLogger(node_name)
        self.clock = MockClock()
        self.publishers_list = []
        self.subscriptions_list = []
        self.timers = []

        import rclpy
        if rclpy._global_client:
            rclpy._global_client.nodes.append(self)

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return self.clock

    def create_publisher(self, msg_type, topic, qos_profile=10):
        pub = Publisher(topic, msg_type)
        self.publishers_list.append(pub)
        return pub

    def create_subscription(self, msg_type, topic, callback, qos_profile=10):
        sub = Subscription(topic, msg_type, callback)
        self.subscriptions_list.append(sub)
        
        import rclpy
        if rclpy._global_client:
            rclpy._global_client.subscribe(topic, sub.handle_raw_message)
        return sub

    def create_timer(self, timer_period_sec, callback):
        timer = NodeTimer(timer_period_sec, callback)
        self.timers.append(timer)
        timer.start()
        return timer

    def destroy_node(self):
        for timer in self.timers:
            timer.stop()
        import rclpy
        if rclpy._global_client and self in rclpy._global_client.nodes:
            rclpy._global_client.nodes.remove(self)

class NodeTimer:
    def __init__(self, period_sec, callback):
        self.period_sec = period_sec
        self.callback = callback
        self.thread = None
        self.running = False

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            time.sleep(self.period_sec)
            if self.running:
                try:
                    self.callback()
                except Exception as e:
                    print(f"[Mock ROS2 Timer Exception]: {e}")

    def stop(self):
        self.running = False
