"""Read the flight controller's MAVROS input. Executed over SSH with ROS 1."""
import struct
import sys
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


def main():
    import rospy
    from mavros_msgs.msg import Mavlink

    last_sent = {}

    def receive(msg):
        if msg.compid != 1 or msg.msgid not in (0, 30, 31, 32) or msg.framing_status != Mavlink.FRAMING_OK:
            return
        now = time.monotonic()
        key = (msg.sysid, msg.msgid)
        if now - last_sent.get(key, -1) < 0.04:
            return
        last_sent[key] = now
        print("MAV " + wire_bytes(msg).hex(), flush=True)

    rospy.init_node("qgc_model_observer", anonymous=True, disable_signals=True)
    rospy.Subscriber("/mavlink/from", Mavlink, receive, queue_size=10, tcp_nodelay=True)
    # Closing the local window closes SSH stdin and releases the subscription.
    try:
        sys.stdin.buffer.read(1)
    finally:
        rospy.signal_shutdown("Viewer closed")


if __name__ == "__main__":
    main()
