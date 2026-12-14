class String:
    def __init__(self, data=""):
        self.data = str(data)

    def to_dict(self):
        return {"data": self.data}

    @classmethod
    def from_dict(cls, d):
        return cls(data=d.get("data", ""))

class Float32MultiArray:
    def __init__(self, data=None):
        self.data = list(data) if data is not None else []

    def to_dict(self):
        return {"data": self.data}

    @classmethod
    def from_dict(cls, d):
        return cls(data=d.get("data", []))
