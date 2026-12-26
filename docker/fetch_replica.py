#!/usr/bin/env python3
"""Fetch only the parts of the public iMAP Replica archive that the demo needs.

The archive (12.4 GB) is read with HTTP range requests, scene by scene, so
that a few scenes can be fetched alone (about 1.5 GB each) and an interrupted
download continues where it stopped. Every file is checked with its CRC.

Usage: fetch_replica.py OUT_DIR [SCENE ...]      (scenes: office0 ... room2)
"""
import http.client
import io
import os
import queue
import re
import struct
import sys
import threading
import time
import zipfile
import zlib

HOST = 'cvg-data.inf.ethz.ch'
PATH = '/nice-slam/data/Replica.zip'
SCENES = ['office0', 'office1', 'office2', 'office3', 'office4',
          'room0', 'room1', 'room2']
BLOCK = 8 << 20   # bytes per request
THREADS = int(os.environ.get('THREADS', '8'))
RETRIES = 12


class RangeReader:
    """Persistent HTTPS connection that returns byte ranges, with retries."""

    def __init__(self):
        self.conn = None

    def get(self, first, last):
        for attempt in range(RETRIES):
            try:
                if self.conn is None:
                    self.conn = http.client.HTTPSConnection(HOST, timeout=60)
                self.conn.request('GET', PATH, headers={
                    'Range': 'bytes={}-{}'.format(first, last)})
                response = self.conn.getresponse()
                data = response.read()
                if response.status == 206 and len(data) == last - first + 1:
                    return data
                raise OSError('HTTP status {}'.format(response.status))
            except (OSError, http.client.HTTPException):
                if self.conn is not None:
                    self.conn.close()
                self.conn = None
                time.sleep(min(2 ** attempt, 30))
        raise OSError('range {}-{} failed'.format(first, last))

    def size(self):
        conn = http.client.HTTPSConnection(HOST, timeout=60)
        conn.request('HEAD', PATH)
        length = int(conn.getresponse().headers['Content-Length'])
        conn.close()
        return length


class RemoteFile(io.RawIOBase):
    """Seekable view of the archive, enough for zipfile to read its index."""

    def __init__(self):
        super().__init__()
        self.reader = RangeReader()
        self.length = self.reader.size()
        self.pos = 0

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = {0: 0, 1: self.pos, 2: self.length}[whence] + offset
        return self.pos

    def readinto(self, buffer):
        count = min(len(buffer), self.length - self.pos)
        if count <= 0:
            return 0
        buffer[:count] = self.reader.get(self.pos, self.pos + count - 1)
        self.pos += count
        return count


def wanted(name, scenes):
    parts = name.split('/')
    if name.endswith('/'):
        return False
    if name == 'Replica/cam_params.json':
        return True
    if len(parts) == 2:
        return parts[1] in {s + '_mesh.ply' for s in scenes}
    if len(parts) == 3:
        return parts[1] in scenes and parts[2] == 'traj.txt'
    return (len(parts) == 4 and parts[1] in scenes and parts[2] == 'results'
            and re.fullmatch(r'(depth\d{6}\.png|frame\d{6}\.jpg)', parts[3])
            is not None)


def save(info, record, out_dir):
    """Unpack one archive member from its raw record and check it."""
    name_len, extra_len = struct.unpack('<HH', record[26:30])
    first = 30 + name_len + extra_len
    data = record[first:first + info.compress_size]
    if info.compress_type == zipfile.ZIP_DEFLATED:
        data = zlib.decompress(data, -15)
    if zlib.crc32(data) != info.CRC:
        raise OSError('bad CRC: ' + info.filename)
    target = os.path.join(out_dir, *info.filename.split('/'))
    os.makedirs(os.path.dirname(target), exist_ok=True)
    with open(target + '.part', 'wb') as f:
        f.write(data)
    os.replace(target + '.part', target)


def worker(jobs, out_dir, errors):
    reader = RangeReader()
    while True:
        try:
            block = jobs.get_nowait()
        except queue.Empty:
            return
        start = block[0][0].header_offset
        try:
            data = reader.get(start, block[-1][1] - 1)
            for info, end in block:
                save(info, data[info.header_offset - start:end - start], out_dir)
        except (OSError, zlib.error) as error:
            errors.append('{}: {}'.format(block[0][0].filename, error))


def make_blocks(files):
    """Group neighbouring files of the archive into requests of about 8 MB."""
    blocks = []
    for info, end in files:
        if (blocks and blocks[-1][-1][1] == info.header_offset
                and end - blocks[-1][0][0].header_offset <= BLOCK):
            blocks[-1].append((info, end))
        else:
            blocks.append([(info, end)])
    return blocks


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out_dir = sys.argv[1]
    scenes = sys.argv[2:] or SCENES
    for scene in scenes:
        if scene not in SCENES:
            sys.exit('unknown scene: ' + scene)
    archive = zipfile.ZipFile(io.BufferedReader(RemoteFile(), 1 << 20))
    infos = sorted(archive.infolist(), key=lambda i: i.header_offset)
    ends = [i.header_offset for i in infos[1:]] + [archive.start_dir]
    files = []
    for info, end in zip(infos, ends):
        if wanted(info.filename, scenes):
            target = os.path.join(out_dir, *info.filename.split('/'))
            if (not os.path.exists(target)
                    or os.path.getsize(target) != info.file_size):
                files.append((info, end))
    # Small files first, then the images in the order of the scenes.
    order = {s: i for i, s in enumerate(scenes)}
    blocks = make_blocks(files)
    blocks.sort(key=lambda b: (
        '/results/' in b[0][0].filename,
        order.get(b[0][0].filename.split('/')[1], -1), b[0][0].header_offset))
    jobs = queue.Queue()
    for block in blocks:
        jobs.put(block)
    print('{} files to fetch, {:.2f} GB'.format(
        len(files), sum(i.compress_size for i, _ in files) / 1e9), flush=True)
    errors = []
    threads = [threading.Thread(target=worker, args=(jobs, out_dir, errors))
               for _ in range(THREADS)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    if errors:
        sys.exit('{} files failed, run again. First: {}'.format(
            len(errors), errors[0]))
    print('done', flush=True)


if __name__ == '__main__':
    main()
