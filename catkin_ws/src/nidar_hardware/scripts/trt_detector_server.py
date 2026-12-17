#!/usr/bin/env python3
"""Survivor-detector inference on the Jetson GPU (TensorRT), served to the flight container.

The flight stack runs in an Ubuntu 20.04 container (ROS Noetic); JetPack 6's TensorRT 10 and CUDA 12
only exist for the 22.04 host. So the YOLO forward pass runs here, on the HOST, with JetPack's own
TensorRT, and survivor_detector.py (hardware.yaml perception.device: trt) sends each frame over a
Unix socket in /dev/shm (the container mounts the host's /dev) and gets the boxes back. Everything
else (rotation, localisation, tracking, confirmation) stays in the node.

    trt_detector_server.py build <model.onnx> <model.engine>     # once per Jetson / JetPack (fp16)
    trt_detector_server.py serve <model.engine> [--socket PATH]  # scripts/jetson_onboard.sh bringup
    trt_detector_server.py bench <model.engine> <image> [seconds]

The ONNX is YOLO26's one-to-many head (output 1 x (4+nc) x 8400: cx cy w h, class scores, in the
640 x 640 letterboxed input), the same head best.pt and the NCNN model run in ultralytics, followed
here by ultralytics' default NMS (IoU 0.7, max 300). Pre-processing is ultralytics' LetterBox
(centred, grey 114, INTER_LINEAR). So the boxes equal best.pt's on the same frame.

Protocol, one request at a time per connection:
    request   '<4sIIIf' b'NTRT', height, width, 3, conf  +  height*width*3 bytes BGR
    response  '<If'     n, inference ms                  +  n*6 float32 (x1 y1 x2 y2 conf cls,
                                                            original image pixels)
Host dependencies: JetPack's python3-libnvinfer, numpy, OpenCV; CUDA through libcudart (ctypes).
"""
import ctypes
import os
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np
import tensorrt as trt

SOCKET = '/dev/shm/nidar_trt_detector.sock'
REQ = struct.Struct('<4sIIIf')
RESP = struct.Struct('<If')
H2D, D2H = 1, 2
IOU, MAX_DET = 0.7, 300          # ultralytics predict defaults


class Cuda:
    def __init__(self):
        for name in ('libcudart.so.12', '/usr/local/cuda/lib64/libcudart.so.12'):
            try:
                self.rt = ctypes.CDLL(name)
                break
            except OSError:
                continue
        else:
            raise OSError('libcudart.so.12 not found (JetPack CUDA runtime)')
        # Without argtypes ctypes passes Python ints as 32-bit C ints: 64-bit pointers truncate.
        vp, sz = ctypes.c_void_p, ctypes.c_size_t
        for fn, args in (('cudaMalloc', [ctypes.POINTER(vp), sz]),
                         ('cudaMemcpyAsync', [vp, vp, sz, ctypes.c_int, vp]),
                         ('cudaStreamCreate', [ctypes.POINTER(vp)]),
                         ('cudaStreamSynchronize', [vp])):
            getattr(self.rt, fn).argtypes = args
            getattr(self.rt, fn).restype = ctypes.c_int
        self.stream = ctypes.c_void_p()
        self.check(self.rt.cudaStreamCreate(ctypes.byref(self.stream)), 'cudaStreamCreate')

    def check(self, err, what):
        if err != 0:
            raise RuntimeError('%s failed: CUDA error %d' % (what, err))

    def malloc(self, nbytes):
        p = ctypes.c_void_p()
        self.check(self.rt.cudaMalloc(ctypes.byref(p), ctypes.c_size_t(nbytes)), 'cudaMalloc')
        return p

    def copy(self, dst, src, nbytes, kind):
        self.check(self.rt.cudaMemcpyAsync(dst, src, ctypes.c_size_t(nbytes), kind, self.stream),
                   'cudaMemcpyAsync')

    def sync(self):
        self.check(self.rt.cudaStreamSynchronize(self.stream), 'cudaStreamSynchronize')


class Detector:
    def __init__(self, engine_path):
        self.logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, 'rb') as f:
            self.engine = trt.Runtime(self.logger).deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError('cannot load %s (built by another TensorRT version? rebuild it)'
                               % engine_path)
        self.ctx = self.engine.create_execution_context()
        self.cuda = Cuda()
        self.io = {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            dtype = np.dtype(trt.nptype(self.engine.get_tensor_dtype(name)))
            host = np.empty(shape, dtype)
            dev = self.cuda.malloc(host.nbytes)
            self.ctx.set_tensor_address(name, dev.value)
            mode = self.engine.get_tensor_mode(name)
            self.io['in' if mode == trt.TensorIOMode.INPUT else 'out'] = (name, host, dev)
        _, inp, _ = self.io['in']
        _, out, _ = self.io['out']
        if inp.shape[1] != 3 or out.ndim != 3 or out.shape[1] < 5:
            raise RuntimeError('expected a YOLO26 one-to-many engine (in 1x3xHxW, out 1x(4+nc)xN); '
                               'got in %s out %s' % (inp.shape, out.shape))
        self.size = inp.shape[2]
        self.lock = threading.Lock()

    def letterbox(self, img):
        """ultralytics LetterBox(new_shape, auto=False, center=True) for one square size."""
        h, w = img.shape[:2]
        r = min(self.size / h, self.size / w)
        nw, nh = int(round(w * r)), int(round(h * r))
        dw, dh = (self.size - nw) / 2, (self.size - nh) / 2
        if (w, h) != (nw, nh):
            img = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
        img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT,
                                 value=(114, 114, 114))
        return img, r, left, top

    def predict(self, bgr, conf):
        """-> (n x 6 float32 [x1 y1 x2 y2 conf cls] in bgr's pixels, inference ms)."""
        h, w = bgr.shape[:2]
        img, r, left, top = self.letterbox(bgr)
        name_in, inp, dev_in = self.io['in']
        name_out, out, dev_out = self.io['out']
        inp[0] = img[:, :, ::-1].transpose(2, 0, 1).astype(inp.dtype) / inp.dtype.type(255)
        with self.lock:
            t = time.time()
            self.cuda.copy(dev_in, inp.ctypes.data, inp.nbytes, H2D)
            if not self.ctx.execute_async_v3(self.cuda.stream.value):
                raise RuntimeError('TensorRT execute failed')
            self.cuda.copy(out.ctypes.data, dev_out, out.nbytes, D2H)
            self.cuda.sync()
            ms = 1000.0 * (time.time() - t)
            pred = out[0].astype(np.float32)
        scores = pred[4:].max(0)
        keep = scores > conf
        if not keep.any():
            return np.zeros((0, 6), np.float32), ms
        cx, cy, bw, bh = pred[:4, keep]
        score, cls = scores[keep], pred[4:, keep].argmax(0).astype(np.float32)
        xyxy = np.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], 1)
        # Class-aware NMS, as ultralytics' non_max_suppression: offset each class apart.
        off = xyxy + cls[:, None] * 7680.0
        idx = cv2.dnn.NMSBoxes(np.c_[off[:, :2], off[:, 2:] - off[:, :2]].tolist(),
                               score.tolist(), conf, IOU)
        idx = np.array(idx, int).reshape(-1)[:MAX_DET]
        det = np.c_[xyxy[idx], score[idx], cls[idx]].astype(np.float32)
        det[:, [0, 2]] = np.clip((det[:, [0, 2]] - left) / r, 0, w)
        det[:, [1, 3]] = np.clip((det[:, [1, 3]] - top) / r, 0, h)
        return det, ms


def recv_exact(conn, n):
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        k = conn.recv_into(view[got:], n - got)
        if k == 0:
            raise ConnectionError('client closed')
        got += k
    return buf


def handle(det, conn):
    with conn:
        while True:
            try:
                magic, h, w, c, conf = REQ.unpack(recv_exact(conn, REQ.size))
            except ConnectionError:
                return
            if magic != b'NTRT' or c != 3:
                return
            frame = np.frombuffer(recv_exact(conn, h * w * 3), np.uint8).reshape(h, w, 3)
            boxes, ms = det.predict(frame, conf)
            conn.sendall(RESP.pack(len(boxes), ms) + boxes.tobytes())


def serve(engine, path):
    det = Detector(engine)
    det.predict(np.zeros((720, 1280, 3), np.uint8), 0.5)          # first-run allocation
    if os.path.exists(path):
        os.unlink(path)
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(path)
    os.chmod(path, 0o666)
    srv.listen(4)
    print('[trt_detector] %s (%dx%d) serving on %s' % (engine, det.size, det.size, path), flush=True)
    try:
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=handle, args=(det, conn), daemon=True).start()
    finally:
        os.unlink(path)


def build(onnx, engine):
    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, logger)
    with open(onnx, 'rb') as f:
        if not parser.parse(f.read()):
            raise RuntimeError('\n'.join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    config = builder.create_builder_config()
    config.set_flag(trt.BuilderFlag.FP16)
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)
    t = time.time()
    plan = builder.build_serialized_network(network, config)
    if plan is None:
        raise RuntimeError('engine build failed')
    with open(engine, 'wb') as f:
        f.write(plan)
    print('built %s in %.0f s (TensorRT %s, fp16)' % (engine, time.time() - t, trt.__version__))


def bench(engine, image, seconds):
    det = Detector(engine)
    frame = cv2.imread(image)
    for _ in range(5):
        det.predict(frame, 0.55)
    lat, gpu = [], []
    t0 = time.time()
    while time.time() - t0 < seconds:
        t = time.time()
        boxes, ms = det.predict(frame, 0.55)
        lat.append(1000.0 * (time.time() - t))
        gpu.append(ms)
    lat = np.array(lat)
    print('%d frames %dx%d: %.1f Hz, end-to-end mean %.1f ms p95 %.1f ms (GPU %.1f ms)'
          % (len(lat), frame.shape[1], frame.shape[0], 1000.0 / lat.mean(), lat.mean(),
             np.percentile(lat, 95), np.mean(gpu)))
    for b in boxes:
        print('  box %.1f %.1f %.1f %.1f conf %.3f' % tuple(b[:5]))


if __name__ == '__main__':
    if len(sys.argv) < 3 or sys.argv[1] not in ('build', 'serve', 'bench'):
        sys.exit(__doc__)
    if sys.argv[1] == 'build':
        build(sys.argv[2], sys.argv[3])
    elif sys.argv[1] == 'serve':
        serve(sys.argv[2], sys.argv[sys.argv.index('--socket') + 1] if '--socket' in sys.argv
              else SOCKET)
    else:
        bench(sys.argv[2], sys.argv[3], float(sys.argv[4]) if len(sys.argv) > 4 else 20.0)
