"""Display camera RGB and uint16 depth with Python's standard library."""
import ast
from io import BytesIO
import math
import struct
import zlib


PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


def _gray_preview(values):
    valid = sorted(value for value in values if math.isfinite(value) and value > 0)
    if not valid:
        return bytes(len(values))
    low = valid[int((len(valid) - 1) * 0.02)]
    high = valid[int((len(valid) - 1) * 0.98)]
    if high <= low:
        return bytes(190 if value > 0 else 0 for value in values)
    factor = 255.0 / (high - low)
    return bytes(0 if not math.isfinite(value) or value <= 0 else
                 max(0, min(255, int((value - low) * factor))) for value in values)


def _paeth(left, up, upper_left):
    estimate = left + up - upper_left
    a, b, c = abs(estimate - left), abs(estimate - up), abs(estimate - upper_left)
    return left if a <= b and a <= c else up if b <= c else upper_left


def _png_pixels(data, depth):
    offset = 8
    width = height = bits = color = None
    chunks = []
    seen_end = False
    while offset + 12 <= len(data):
        size = struct.unpack_from('>I', data, offset)[0]
        kind = data[offset + 4:offset + 8]
        end = offset + 12 + size
        if end > len(data):
            raise ValueError('PNG 数据不完整')
        body = data[offset + 8:offset + 8 + size]
        expected_crc = struct.unpack_from('>I', data, end - 4)[0]
        if zlib.crc32(kind + body) & 0xffffffff != expected_crc:
            raise ValueError('PNG 校验失败：' + kind.decode('ascii', 'replace'))
        if kind == b'IHDR':
            if len(body) != 13:
                raise ValueError('PNG 文件头无效')
            width, height, bits, color, compression, filtering, interlace = struct.unpack('>IIBBBBB', body)
            if not width or not height or width * height > 50_000_000:
                raise ValueError('图像尺寸无效或过大')
            if compression != 0 or filtering != 0 or interlace != 0:
                raise ValueError('暂不支持此 PNG 压缩或隔行格式')
        elif kind == b'IDAT':
            chunks.append(body)
        elif kind == b'IEND':
            seen_end = True
            break
        offset = end
    if not seen_end or width is None or not chunks:
        raise ValueError('PNG 缺少完整的图像数据')
    channels = {0: 1, 2: 3, 6: 4}.get(color)
    if channels is None or (bits, color) not in ((8, 0), (16, 0), (8, 2), (8, 6)):
        raise ValueError('暂不支持此 PNG 像素格式：位深=%s，颜色类型=%s' % (bits, color))
    bytes_per_pixel = channels * (bits // 8)
    stride = width * bytes_per_pixel
    expected = height * (stride + 1)
    inflater = zlib.decompressobj()
    raw = inflater.decompress(b''.join(chunks), expected + 1) + inflater.flush()
    if len(raw) != expected:
        raise ValueError('PNG 解压后的像素长度不符')
    pixels = bytearray(height * stride)
    previous = bytearray(stride)
    source = 0
    for row_number in range(height):
        filter_type = raw[source]
        current = bytearray(raw[source + 1:source + 1 + stride])
        source += 1 + stride
        if filter_type not in (0, 1, 2, 3, 4):
            raise ValueError('PNG 行过滤器无效')
        if filter_type:
            for i in range(stride):
                left = current[i - bytes_per_pixel] if i >= bytes_per_pixel else 0
                up = previous[i]
                upper_left = previous[i - bytes_per_pixel] if i >= bytes_per_pixel else 0
                if filter_type == 1:
                    predictor = left
                elif filter_type == 2:
                    predictor = up
                elif filter_type == 3:
                    predictor = (left + up) // 2
                else:
                    predictor = _paeth(left, up, upper_left)
                current[i] = (current[i] + predictor) & 255
        pixels[row_number * stride:(row_number + 1) * stride] = current
        previous = current
    if bits == 16:
        values = [item[0] for item in struct.iter_unpack('>H', pixels)]
        return _gray_preview(values), width, height, 'L'
    if color == 0:
        return (_gray_preview(pixels) if depth else bytes(pixels)), width, height, 'L'
    return bytes(pixels), width, height, 'RGB' if color == 2 else 'RGBA'


def _npy_pixels(data):
    if len(data) < 12:
        raise ValueError('NPY 数据不完整')
    version = tuple(data[6:8])
    if version == (1, 0):
        header_length = struct.unpack_from('<H', data, 8)[0]
        header_start = 10
    elif version in ((2, 0), (3, 0)):
        header_length = struct.unpack_from('<I', data, 8)[0]
        header_start = 12
    else:
        raise ValueError('不支持的 NPY 版本')
    header = ast.literal_eval(data[header_start:header_start + header_length].decode('latin1'))
    shape = header.get('shape')
    if (not isinstance(shape, tuple) or len(shape) != 2 or
            not all(type(value) is int and value > 0 for value in shape)):
        raise ValueError('仅支持二维深度 NPY')
    height, width = shape
    if width * height > 50_000_000 or header.get('fortran_order'):
        raise ValueError('NPY 图像过大或存储顺序不支持')
    descr = header.get('descr')
    formats = {'<u2': '<H', '>u2': '>H', '<f4': '<f', '>f4': '>f'}
    if descr not in formats:
        raise ValueError('不支持的 NPY 深度类型：%s' % descr)
    payload = data[header_start + header_length:]
    item_size = struct.calcsize(formats[descr])
    if len(payload) != width * height * item_size:
        raise ValueError('NPY 像素长度不符')
    values = [item[0] for item in struct.iter_unpack(formats[descr], payload)]
    return _gray_preview(values), width, height, 'L'


def display_pixels(data, depth=False):
    """Return (8-bit bytes, width, height, mode); never alter the original file."""
    if not isinstance(data, (bytes, bytearray)) or not data:
        raise ValueError('图像文件为空')
    if data.startswith(PNG_SIGNATURE):
        return _png_pixels(data, depth)
    if data.startswith(b'\x93NUMPY'):
        return _npy_pixels(data)
    try:
        from PIL import Image
        with Image.open(BytesIO(data)) as image:
            image.load()
            image = image.convert('RGB')
            return image.tobytes(), image.width, image.height, 'RGB'
    except Exception as error:
        raise ValueError('无法读取该图像格式：%s' % error) from error
