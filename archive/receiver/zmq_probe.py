import struct, time, collections
import zmq

s = zmq.Context().socket(zmq.SUB)
s.setsockopt_string(zmq.SUBSCRIBE, '')
s.connect('tcp://127.0.0.1:5555')

counts = collections.Counter()
t0 = time.time()
while True:
    hdr, jpg = s.recv_multipart()
    sim, wall, w, h, cam = struct.unpack('<ddIII', hdr)
    counts[cam] += 1
    if time.time() - t0 >= 1:
        print(dict(counts))
        counts.clear(); t0 = time.time()
