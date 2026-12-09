"""Read the flight controller's MAVROS input. Executed over SSH with ROS 1."""
import json
import math
import struct
import sys
import threading
import time


def wire_bytes(msg):
    if msg.magic == 253:
        header = bytes((253, msg.len, msg.incompat_flags, msg.compat_flags,
                        msg.seq, msg.sysid, msg.compid)) + msg.msgid.to_bytes(3, "little")
    elif msg.magic == 254:
        header = bytes((254, msg.len, msg.seq, msg.sysid, msg.compid, msg.msgid))
    else:
        raise ValueError("Unsupported MAVLink framing")
    payload = struct.pack("<{}Q".format(len(msg.payload64)), *msg.payload64)
    signature = bytes(msg.signature) if msg.magic == 253 and msg.incompat_flags & 1 else b""
    return header + payload[:msg.len] + struct.pack("<H", msg.checksum) + signature


def mpc_reference(msg):
    """Both generations of /mpc/debug store absolute, translated NED metres."""
    identity = getattr(msg, "id", None)
    if identity is not None:
        valid = identity.ref_valid
        segment = identity.sent_run + "/" + identity.task
    else:
        valid = msg.mode == "OFFBOARD"
        segment = msg.task
    p = msg.ref.pos
    xyz = (p.n, p.e, p.d)
    return (*(xyz if valid and all(map(math.isfinite, xyz)) else (None, None, None)), segment)


def main():
    import rospy
    from genpy.dynamic import generate_dynamic
    from mavros_msgs.msg import Mavlink

    last_sent = {}
    systems = set()
    schemas = {}
    output_lock = threading.Lock()
    references_only = "--reference-only" in sys.argv

    def send(line):
        with output_lock:
            print(line, flush=True)

    def receive(msg):
        if msg.compid != 1 or msg.msgid not in (0, 30, 31, 32, 85) or msg.framing_status != Mavlink.FRAMING_OK:
            return
        systems.add(msg.sysid)
        if references_only:
            return
        now = time.monotonic()
        key = (msg.sysid, msg.msgid)
        if now - last_sent.get(key, -1) < 0.04:
            return
        last_sent[key] = now
        send("MAV " + wire_bytes(msg).hex())

    def receive_reference(raw):
        if len(systems) != 1:
            return
        header = raw._connection_header
        name = header["type"]
        if name not in ("tandem_msgs/PilotDebug", "tandem_msgs/SimpleMpcDebug"):
            return
        key = header["md5sum"]
        if key not in schemas:
            schemas[key] = generate_dynamic(name, header["message_definition"])[name]
        msg = schemas[key]().deserialize(raw._buff)
        n, e, d, segment = mpc_reference(msg)
        stamp = msg.header.stamp.to_nsec() // 1000
        send("REF " + json.dumps([next(iter(systems)), stamp, n, e, d, segment], allow_nan=False))

    rospy.init_node("qgc_model_observer", anonymous=True, disable_signals=True)
    rospy.Subscriber("/mavlink/from", Mavlink, receive, queue_size=10, tcp_nodelay=True)
    rospy.Subscriber("/mpc/debug", rospy.AnyMsg, receive_reference, queue_size=30, tcp_nodelay=True)
    # Closing the local window closes SSH stdin and releases the subscription.
    try:
        sys.stdin.buffer.read(1)
    finally:
        rospy.signal_shutdown("Viewer closed")


if __name__ == "__main__":
    main()
