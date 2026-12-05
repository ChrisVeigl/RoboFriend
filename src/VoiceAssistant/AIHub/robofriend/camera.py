"""Webcam: take one picture on request (OpenCV, DirectShow on Windows)."""

try:
    import cv2  # pip install opencv-python
except ImportError:
    cv2 = None

from .text_utils import contains_phrase, normalize_text  # noqa: F401  (used by assistant.py)


def list_cameras(max_index=6):

    if cv2 is None:
        print("OpenCV is not installed: pip install opencv-python")
        return

    print(f"Probing webcams 0-{max_index - 1}...")

    for i in range(max_index):
        cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)
        ok = cap.isOpened()
        if ok:
            ok, _ = cap.read()
        cap.release()
        print(f"  Camera {i}: {'available' if ok else '-'}")


class Camera:

    def __init__(self, index=0, warmup_frames=15, max_size=768, jpeg_quality=90,
                 snapshot_path=None):

        self.index = index
        self.warmup_frames = warmup_frames
        self.max_size = max_size
        self.jpeg_quality = jpeg_quality
        self.snapshot_path = snapshot_path

    @property
    def available(self):
        return cv2 is not None

    def capture(self):
        """Open the webcam, let it settle, grab one frame. Returns JPEG bytes or None."""

        if cv2 is None:
            print("[CAMERA] OpenCV not installed (pip install opencv-python).")
            return None

        cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW)

        try:
            if not cap.isOpened():
                print(f"[CAMERA] Cannot open camera {self.index}.")
                return None

            frame = None

            # Discard warm-up frames (auto exposure); keep the last good one.
            for _ in range(max(1, self.warmup_frames)):
                ok, grabbed = cap.read()
                if ok:
                    frame = grabbed

            if frame is None:
                print("[CAMERA] Camera opened but delivered no frames.")
                return None

            height, width = frame.shape[:2]
            scale = self.max_size / max(height, width)

            if scale < 1.0:
                frame = cv2.resize(frame, (int(width * scale), int(height * scale)),
                                   interpolation=cv2.INTER_AREA)

            ok, buffer = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])

            if not ok:
                print("[CAMERA] JPEG encoding failed.")
                return None

            data = buffer.tobytes()

            print(f"[CAMERA] Picture taken: {frame.shape[1]}x{frame.shape[0]} px, "
                  f"{len(data) / 1024:.0f} KB")

            if self.snapshot_path:
                try:
                    with open(self.snapshot_path, "wb") as f:
                        f.write(data)
                except OSError as error:
                    print("[CAMERA] Could not save snapshot:", error)

            return data

        except Exception as error:  # noqa: BLE001
            print("[CAMERA] Error:", error)
            return None

        finally:
            cap.release()
