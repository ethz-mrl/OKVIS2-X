#!/usr/bin/env python3
"""Fetch the labelled ground truth clouds (257 MB) named in eval/findanything.

Usage: fetch_groundtruth.py OUT_DIR
Google Drive sometimes answers "Quota exceeded"; try again some hours later.
"""
import os
import shutil
import sys
import urllib.request
import zipfile

URL = ('https://drive.usercontent.google.com/download'
       '?id=1NhQIM5PCH5L5vkZDSRq6YF1bRaSX2aem&export=download&confirm=t')


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out_dir = sys.argv[1]
    os.makedirs(out_dir, exist_ok=True)
    archive = os.path.join(out_dir, 'replica-semantic-saved-maps-gt.zip')
    if not zipfile.is_zipfile(archive):
        with urllib.request.urlopen(URL, timeout=120) as response, \
                open(archive + '.part', 'wb') as f:
            shutil.copyfileobj(response, f)
        if not zipfile.is_zipfile(archive + '.part'):
            with open(archive + '.part', 'rb') as f:
                page = f.read(20000).decode('utf-8', 'replace')
            os.remove(archive + '.part')
            reason = 'quota exceeded' if 'Quota' in page else 'no zip file received'
            sys.exit('Google Drive: ' + reason + ', try again later')
        os.replace(archive + '.part', archive)
    root = os.path.realpath(out_dir)
    with zipfile.ZipFile(archive) as z:
        for name in z.namelist():
            target = os.path.realpath(os.path.join(root, name))
            if not target.startswith(root + os.sep):
                sys.exit('unsafe path in the archive: ' + name)
        z.extractall(out_dir)
    print('ground truth in', out_dir)


if __name__ == '__main__':
    main()
