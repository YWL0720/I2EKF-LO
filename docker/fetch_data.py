#!/usr/bin/env python3
"""Download sequences of the paper: fetch_data.py <data> [<sequence>...]  (default: corridor)

HIT-TIB, the authors' own bags (Google Drive folder of the README): corridor 0.7 GB, dance 0.4, normal 0.4,
hall 1.4, parking 1.5. NTU VIRAL (Hugging Face copy of its authors, CC BY-NC-SA 4.0), zip files with all the
sensors: eee_01 4.5 GB, eee_02 3.7, eee_03 2.0, rtp_01 5.3, rtp_02 5.6, rtp_03 4.3. Interrupted downloads resume.
"""
import os
import re
import shutil
import subprocess
import sys
import urllib.request
import zipfile

DRIVE = {
    "corridor": "1f_aTsM195K_UVREz0BxzMtJ_AiyyiqhH",
    "dance": "10YPKlGJoe71EPdncZX_ZCjicLz9m1ss9",
    "hall": "1eGh2HezSTWVU2Y-OpJc8S7odKDsi0ooX",
    "normal": "1P3HXUPJsv98FQk7U1yQ1aP2BgHPxRl5O",
    "parking": "1kFhgCHmswb8qJZ0KayIs2GI0TYAWQpb9",
}
DRIVE_URL = "https://drive.usercontent.google.com/download?export=download&id="
NTU = ("eee_01", "eee_02", "eee_03", "rtp_01", "rtp_02", "rtp_03")
NTU_URL = "https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/resolve/main/"


def curl(url, path):
    """Download with curl, which resumes and retries."""
    subprocess.run(["curl", "-fL", "--retry", "20", "--retry-delay", "5", "-C", "-", "-o", path, url], check=True)


def fetch_drive(name, bag):
    """Google Drive asks for a confirmation that it cannot scan big files for viruses."""
    url = DRIVE_URL + DRIVE[name]
    with urllib.request.urlopen(url, timeout=60) as answer:
        page = answer.read(20000).decode("utf-8", "replace")
    token = re.search(r'name="uuid" value="([^"]+)"', page)
    if token is None:
        sys.exit("Google Drive did not offer %s (quota?): try again later" % name)
    curl(url + "&confirm=t&uuid=" + token.group(1), bag + ".part")
    with open(bag + ".part", "rb") as handle:
        if not handle.read(8).startswith(b"#ROSBAG"):
            sys.exit("%s.part is not a bag" % bag)
    os.replace(bag + ".part", bag)


def fetch_ntu(name, bag, data):
    """The bag of the sequence, without the other files of the archive."""
    curl(NTU_URL + "ground_truth/%s/ground_truth.csv" % name, os.path.join(data, name + "_ground_truth.csv"))
    archive = os.path.join(data, name + ".zip")
    curl(NTU_URL + "sequences/%s.zip" % name, archive)
    with zipfile.ZipFile(archive) as content:
        member = next(m for m in content.namelist() if m.endswith(name + ".bag"))
        with content.open(member) as source, open(bag + ".part", "wb") as target:
            shutil.copyfileobj(source, target, 1 << 22)
    os.replace(bag + ".part", bag)
    os.remove(archive)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    data = sys.argv[1]
    os.makedirs(data, exist_ok=True)
    for name in sys.argv[2:] or ["corridor"]:
        bag = os.path.join(data, name + ".bag")
        if os.path.exists(bag):
            print("%s: already there" % name)
        elif name in DRIVE:
            fetch_drive(name, bag)
        elif name in NTU:
            fetch_ntu(name, bag, data)
        else:
            sys.exit("unknown sequence %s" % name)


if __name__ == "__main__":
    main()
