"""Cuts frames out of the feed socket's byte stream, which arrives in reads of any size."""


class OutOfStep(ValueError):
    """The stream no longer lines up with the packets: the link closes and connects again."""


class FrameReader:
    """Keeps the bytes of a frame until it is whole. One reader per connection.

    Example:
        reader = FrameReader(layout, max_jpeg_bytes=1_000_000)
        for header, jpeg in reader.feed(sock.recv(65536)):
            ...
    """

    def __init__(self, layout, max_jpeg_bytes):
        self._layout = layout
        self._max_jpeg_bytes = max_jpeg_bytes
        self._buffer = bytearray()
        self._header = None  # the header of the frame being read, once it is whole

    def feed(self, data):
        """Add data and return the (FeedHeader, JPEG bytes) of every frame it completes.

        Raises OutOfStep for a wrong packet type or a JPEG longer than max_jpeg_bytes.
        """
        self._buffer += data
        frames = []
        while True:
            frame = self._next_frame()
            if frame is None:
                return frames
            frames.append(frame)

    def _next_frame(self):
        if self._header is None:
            if len(self._buffer) < self._layout.header_bytes:
                return None
            self._header = self._take_header()
        length = self._header.jpeg_length
        if len(self._buffer) < length:
            return None
        jpeg = bytes(self._buffer[:length])
        del self._buffer[:length]
        header, self._header = self._header, None
        return header, jpeg

    def _take_header(self):
        size = self._layout.header_bytes
        try:
            header = self._layout.parse_header(bytes(self._buffer[:size]))
        except ValueError as error:
            raise OutOfStep(str(error)) from error
        if header.jpeg_length > self._max_jpeg_bytes:
            raise OutOfStep(
                f"a JPEG of {header.jpeg_length} bytes, more than {self._max_jpeg_bytes}"
            )
        del self._buffer[:size]
        return header
