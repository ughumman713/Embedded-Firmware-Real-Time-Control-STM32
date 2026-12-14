class Header:
    class Stamp:
        def __init__(self, sec=0, nanosec=0):
            self.sec = sec
            self.nanosec = nanosec

        def to_dict(self):
            return {"sec": self.sec, "nanosec": self.nanosec}

    def __init__(self):
        self.stamp = self.Stamp()

    def to_dict(self):
        return {"stamp": self.stamp.to_dict()}

class JointState:
    def __init__(self):
        self.header = Header()
        self.name = []
        self.position = []
        self.velocity = []
        self.effort = []

    def to_dict(self):
        return {
            "header": self.header.to_dict(),
            "name": self.name,
            "position": self.position,
            "velocity": self.velocity,
            "effort": self.effort
        }

    @classmethod
    def from_dict(cls, d):
        obj = cls()
        h_data = d.get("header", {})
        s_data = h_data.get("stamp", {})
        obj.header.stamp.sec = s_data.get("sec", 0)
        obj.header.stamp.nanosec = s_data.get("nanosec", 0)
        obj.name = d.get("name", [])
        obj.position = d.get("position", [])
        obj.velocity = d.get("velocity", [])
        obj.effort = d.get("effort", [])
        return obj
