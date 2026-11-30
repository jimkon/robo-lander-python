"""Read the Java serialization records used by the original map files."""

import struct
from io import BytesIO


JAVA_BASE_WIRE_HANDLE = 0x7E0000
JAVA_MAP_HEADER = b"\xac\xed\x00\x05"
SERIAL_VERSION_UID_BYTES = 8
SC_WRITE_METHOD = 0x01

_MAP_CLASSES = {
    "simulator.Map", "misc.V", "misc.Line", "java.util.Vector",
    "[Ljava.lang.Object;", "[Lmisc.V;", "[[Lmisc.V;", "[D", "[[D",
}
_PRIMITIVES = {"D": ">d", "I": ">i", "Z": ">?"}


class _MapReader:
    def __init__(self, data):
        self.stream = BytesIO(data)
        self.handles = []

    def read(self, size):
        value = self.stream.read(size)
        if len(value) != size:
            raise ValueError("Truncated Java map")
        return value

    def unpack(self, fmt):
        return struct.unpack(fmt, self.read(struct.calcsize(fmt)))[0]

    def utf(self):
        return self.read(self.unpack(">H")).decode("ascii")

    def remember(self, value):
        self.handles.append(value)
        return value

    def class_desc(self):
        tag = self.read(1)
        if tag == b"r":  # TC_CLASSDESC
            name = self.utf()
            if name not in _MAP_CLASSES:
                raise ValueError(f"Unsupported Java map class: {name}")
            self.read(SERIAL_VERSION_UID_BYTES)
            fields = []
            flags = self.unpack(">B")
            desc = self.remember((name, flags, fields))
            for _ in range(self.unpack(">H")):
                kind = self.read(1).decode("ascii")
                field = self.utf()
                if kind in ("L", "["):
                    self.value()  # Serialized field type signature.
                elif kind not in _PRIMITIVES:
                    raise ValueError(f"Unsupported Java map field type: {kind}")
                fields.append((kind, field))
            if self.read(2) != b"xp":  # End annotations, then no serializable superclass.
                raise ValueError("Unsupported Java map class descriptor")
            return desc
        if tag == b"q":  # TC_REFERENCE
            return self.reference()
        raise ValueError("Expected a Java map class descriptor")

    def reference(self):
        index = self.unpack(">I") - JAVA_BASE_WIRE_HANDLE
        if not 0 <= index < len(self.handles):
            raise ValueError("Invalid Java map object reference")
        return self.handles[index]

    def value(self):
        tag = self.read(1)
        if tag == b"p":  # TC_NULL
            return None
        if tag == b"q":  # TC_REFERENCE
            return self.reference()
        if tag == b"t":  # TC_STRING
            return self.remember(self.utf())
        if tag == b"s":  # TC_OBJECT
            name, flags, fields = self.class_desc()
            obj = self.remember({"class": name})
            for kind, field in fields:
                obj[field] = self.unpack(_PRIMITIVES[kind]) if kind in _PRIMITIVES else self.value()
            if flags & SC_WRITE_METHOD and self.read(1) != b"x":  # Empty Vector writeObject annotation.
                raise ValueError("Unsupported Java map object annotation")
            return obj
        if tag == b"u":  # TC_ARRAY
            name, _, _ = self.class_desc()
            values = self.remember([])
            count = self.unpack(">i")
            if not 0 <= count <= len(self.stream.getbuffer()) - self.stream.tell():
                raise ValueError("Invalid Java map array length")
            for _ in range(count):
                values.append(self.unpack(">d") if name == "[D" else self.value())
            return values
        raise ValueError(f"Unsupported Java map record: {tag.hex()}")


def read_java_map(data):
    try:
        original = _MapReader(data[len(JAVA_MAP_HEADER):]).value()
        if original["class"] != "simulator.Map":
            raise ValueError("Expected a serialized Robo Lander map")
        gravity = original["g"]
        vector = original["lines"]
        lines = vector["elementData"][:vector["elementCount"]]
        return {
            "gravity": [gravity["x"], gravity["y"]],
            "start": [original["starting_x"], original["starting_y"]],
            "lines": [
                {"points": [[p["x"], p["y"]] for p in line["points"]],
                 "printDistances": line["printDistances"]}
                for line in lines
            ],
        }
    except (KeyError, TypeError, RecursionError) as exc:
        raise ValueError("Invalid Java map data") from exc

