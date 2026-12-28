"""Display-only conversions. Never publish a lossy preview as metric depth."""
import base64
import io
import math
import struct

from PIL import Image


def thumbnail(msg, bounds=(160, 120)):
    if hasattr(msg, "format"):
        if len(msg.data) > 384_000:
            raise ValueError("壓縮影像超過 375 KiB")
        try:
            with Image.open(io.BytesIO(msg.data), formats=("JPEG", "PNG")) as im:
                if im.width*im.height > 16_777_216:
                    raise ValueError("來源影像尺寸過大")
                im.thumbnail(bounds)
                return im.convert("RGB")
        except (Image.DecompressionBombError, OSError, SyntaxError, ValueError) as exc:
            raise ValueError("無法解碼 JPEG 或 PNG，請檢查格式與尺寸") from exc

    w, h, fmt = msg.width, msg.height, msg.encoding.lower()
    size = {"rgb8":3, "bgr8":3, "rgba8":4, "bgra8":4, "mono8":1,
            "8uc1":1, "16uc1":2, "mono16":2, "32fc1":4}.get(fmt)
    if not size:
        raise ValueError("影像格式不支援")
    if not w or not h or msg.step < w*size or len(msg.data) < h*msg.step:
        raise ValueError("影像尺寸錯誤")
    stride = max(1, math.ceil(w/bounds[0]), math.ceil(h/bounds[1]))
    dims = math.ceil(w/stride), math.ceil(h/stride)
    out = bytearray()
    for y in range(0, h, stride):
        start = y*msg.step
        row = bytearray(dims[0]*size)
        for c in range(size):
            row[c::size] = msg.data[start+c:start+w*size:stride*size]
        out.extend(row)
    if fmt in ("16uc1", "mono16", "32fc1"):
        code = (">" if msg.is_bigendian else "<")+("f" if size == 4 else "H")
        scale = 22 if size == 4 else .022
        out = bytes(round(255-v*scale) if 0 < v < 255/scale else 0
                    for v, in struct.iter_unpack(code, out))
        size = 1
    if size == 1:
        return Image.frombytes("L", dims, bytes(out))
    mode = "RGBA" if size == 4 else "RGB"
    return Image.frombytes(mode, dims, bytes(out), "raw", fmt[:-1].upper()).convert("RGB")


def encode(im, quality):
    stream = io.BytesIO()
    im.save(stream, format="JPEG", quality=quality)
    return stream.getvalue()


class Frame:
    """One thumbnail per sample. Share encoded variants among viewers."""
    def __init__(self, msg):
        self.image = thumbnail(msg)
        self.variants = {}

    def jpeg(self, quality):
        if quality not in self.variants:
            data = encode(self.image, quality)
            if len(self.variants) >= 8:
                self.variants.clear()
            self.variants[quality] = dict(src="data:image/jpeg;base64,"+base64.b64encode(data).decode(),
                                          quality=quality, w=self.image.width, h=self.image.height)
        return self.variants[quality]
