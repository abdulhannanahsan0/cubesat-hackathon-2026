# infer_onnx.py — YOLOv8n vehicle detector, ONNX Runtime CPU (Raspberry Pi 5 / laptop)
#
#   python infer_onnx.py --mode benchmark [--images DIR] [--n 200]      # measured FPS + device info -> JSON
#   python infer_onnx.py --mode image --image photo.jpg [--output out.jpg]
#   python infer_onnx.py --mode image --image DIR --output OUT_DIR       # whole folder
#   python infer_onnx.py --mode camera [--camera 0] [--seconds 30] [--save-dir frames/] [--show]
#
# Paths default to files next to this script (the first version hard-coded
# C:\projects\..., which does not exist on the Pi). Camera mode is headless by
# default — opencv-python-headless has no imshow — and prints FPS instead.

import argparse
import glob
import json
import os
import platform
import time

import cv2
import numpy as np

from detector import DEFAULT_MODEL, Detector, draw

IMG_EXT = (".jpg", ".jpeg", ".png", ".bmp")


def list_images(path):
    if os.path.isdir(path):
        return sorted(f for f in glob.glob(os.path.join(path, "*")) if f.lower().endswith(IMG_EXT))
    return [path]


def device_info():
    info = {"machine": platform.machine(), "python": platform.python_version(), "system": platform.platform()}
    try:
        model = open("/proc/device-tree/model").read().strip("\x00\n")
        info["board"] = model
    except OSError:
        pass
    try:
        for ln in open("/proc/cpuinfo"):
            if ln.lower().startswith(("model name", "cpu part")):
                info["cpu"] = ln.split(":", 1)[1].strip()
                break
    except OSError:
        pass
    info["cores"] = os.cpu_count()
    try:
        t = int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000
        info["cpu_temp_c"] = t
    except (OSError, ValueError):
        pass
    import onnxruntime
    info["onnxruntime"] = onnxruntime.__version__
    return info


def benchmark(det, images, n, out_json):
    files = list_images(images)[:n] if images else []
    if not files:
        print("No benchmark images given — timing on random 1920x1080 frames (latency only, no detections).")
    frames = [cv2.imread(f) for f in files] or [np.random.randint(0, 255, (1080, 1920, 3), np.uint8) for _ in range(20)]
    for _ in range(10):                                             # warm-up
        det.detect(frames[0])
    tot, inf, ndet = [], [], []
    loops = max(1, n // len(frames)) if not files else 1
    for _ in range(loops):
        for img in frames:
            dets, t = det.detect(img)
            tot.append(t["total_ms"]); inf.append(t["infer_ms"]); ndet.append(len(dets))
    res = {"device": device_info(), "model": os.path.basename(det.model_path), "resize": det.resize,
           "threads": det.sess.get_session_options().intra_op_num_threads, "frames": len(tot),
           "images": images or "random", "end_to_end_ms_mean": round(float(np.mean(tot)), 1),
           "end_to_end_ms_p95": round(float(np.percentile(tot, 95)), 1),
           "inference_ms_mean": round(float(np.mean(inf)), 1),
           "fps_end_to_end": round(1000 / float(np.mean(tot)), 2),
           "fps_inference_only": round(1000 / float(np.mean(inf)), 2),
           "detections_per_image": round(float(np.mean(ndet)), 1)}
    if "cpu_temp_c" in res["device"]:
        try:
            res["cpu_temp_after_c"] = int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000
        except OSError:
            pass
    print(json.dumps(res, indent=2))
    verdict = "meets" if res["fps_end_to_end"] >= 10 else "is below"
    print(f"\nMeasured end-to-end {res['fps_end_to_end']} FPS on {res['device'].get('board', res['device']['machine'])} "
          f"— {verdict} the 10 FPS target.")
    if out_json:
        json.dump(res, open(out_json, "w"), indent=2)
        print(f"saved {out_json}")


def run_images(det, src, out):
    files = list_images(src)
    if out and len(files) > 1:
        os.makedirs(out, exist_ok=True)
    for f in files:
        img = cv2.imread(f)
        if img is None:
            print(f"skip {f}: unreadable"); continue
        dets, t = det.detect(img)
        print(f"{os.path.basename(f)}: {len(dets)} vehicles in {t['total_ms']:.1f} ms")
        for i, d in enumerate(dets):
            print(f"  [{i + 1}] conf={d['conf']:.3f} box={tuple(int(v) for v in d['box'])}")
        res = draw(img.copy(), dets, f"{len(dets)} vehicles  {t['total_ms']:.0f} ms")
        dst = (os.path.join(out, os.path.basename(f)) if out and len(files) > 1 else
               out or os.path.splitext(f)[0] + "_det.jpg")
        cv2.imwrite(dst, res)
        with open(os.path.splitext(dst)[0] + ".json", "w") as jf:
            json.dump({"image": f, "detections": dets, "timing_ms": t}, jf, indent=2)
        print(f"  saved {dst}")


def run_camera(det, cam, seconds, save_dir, show):
    cap = cv2.VideoCapture(cam)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    if not cap.isOpened():
        raise SystemExit(f"camera {cam} not available")
    if save_dir:
        os.makedirs(save_dir, exist_ok=True)
    t_end = time.time() + seconds if seconds else None
    n, fps = 0, 0.0
    while t_end is None or time.time() < t_end:
        ok, frame = cap.read()
        if not ok:
            print("camera stopped delivering frames"); break
        t0 = time.perf_counter()
        dets, _ = det.detect(frame)
        dt = time.perf_counter() - t0
        fps = 0.9 * fps + 0.1 / dt if n else 1 / dt
        n += 1
        if n % 10 == 0:
            print(f"\rframe {n}  {fps:.1f} FPS  {len(dets)} vehicles   ", end="", flush=True)
        if save_dir and n % 15 == 0:
            cv2.imwrite(os.path.join(save_dir, f"frame_{n:05d}.jpg"), draw(frame, dets, f"{fps:.1f} FPS"))
        if show:
            cv2.imshow("Vehicle detection", draw(frame, dets, f"{fps:.1f} FPS"))
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    cap.release()
    print(f"\n{n} frames, {fps:.1f} FPS (smoothed)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="benchmark", choices=["benchmark", "image", "camera"])
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--resize", default="letterbox", choices=["letterbox", "stretch"])
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--image", help="image file or folder (mode image)")
    ap.add_argument("--images", help="folder of benchmark images (mode benchmark)")
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--output")
    ap.add_argument("--json", default="benchmark_result.json")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=0)
    ap.add_argument("--save-dir")
    ap.add_argument("--show", action="store_true", help="needs a desktop OpenCV build (not -headless)")
    a = ap.parse_args()
    det = Detector(a.model, a.threads, a.conf, resize=a.resize)
    if a.mode == "benchmark":
        benchmark(det, a.images, a.n, a.json)
    elif a.mode == "image":
        if not a.image:
            ap.error("--image is required in image mode")
        run_images(det, a.image, a.output)
    else:
        run_camera(det, a.camera, a.seconds, a.save_dir, a.show)
