#!/usr/bin/env python3
"""replay_bags.py: the replay gate's kept records as the files of a release of their own (roadmap item 46).

  pack RECORD... --out DIR [--tag TAG]   each record's directory (log/tools/replay/regression/RUN) as one tar stream
                                         cut into parts of 1.9 GB at the most (a release's file is 2 GB at the most);
                                         writes the parts and DIR/replay_bags_manifest.json: the tag, the address, each
                                         part's name, size and SHA-256, and each file's size and SHA-256
  fetch --dest DIR [--cache DIR]         downloads the parts the manifest names (or takes them from the cache),
                                         checks each part's SHA-256, joins them and unpacks every record under
                                         DIR/RUN, then checks each file as `verify` does
  verify --dir DIR                       checks each file under DIR/RUN against the manifest's size and SHA-256

The manifest read by fetch and verify is tools/replay_bags_manifest.json unless --manifest names another. A record
is published once: a new record goes out under a new tag. Standard library alone.
"""

import argparse
import hashlib
import json
import sys
import tarfile
import urllib.request
from pathlib import Path

MANIFEST = Path(__file__).with_name("replay_bags_manifest.json")
SCHEMA = "drone_city_nav_replay_bags_manifest_v1"
BASE_URL = "https://github.com/formiat/px4-ros2-drone-nav/releases/download"
PART_BYTES = 1_900_000_000
CHUNK_BYTES = 8 * 1024 * 1024


class PartWriter:
    """A file object for tarfile that rolls over to the next part at PART_BYTES and digests each part."""

    def __init__(self, out_dir: Path, stem: str) -> None:
        self.out_dir, self.stem, self.parts = out_dir, stem, []
        self.file, self.digest, self.size = None, None, 0

    def _open(self) -> None:
        name = f"{self.stem}.tar.part{len(self.parts):02d}"
        self.file, self.digest, self.size = (self.out_dir / name).open("wb"), hashlib.sha256(), 0
        self.parts.append({"name": name})

    def _close(self) -> None:
        self.file.close()
        self.parts[-1].update(size_bytes=self.size, sha256=self.digest.hexdigest())
        self.file = None

    def write(self, data: bytes) -> int:
        view = memoryview(data)
        while view:
            if self.file is None:
                self._open()
            piece = view[: PART_BYTES - self.size]
            self.file.write(piece)
            self.digest.update(piece)
            self.size += len(piece)
            view = view[len(piece) :]
            if self.size == PART_BYTES:
                self._close()
        return len(data)

    def close(self) -> list:
        if self.file is not None:
            self._close()
        return self.parts


def file_digest(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        while chunk := file.read(CHUNK_BYTES):
            digest.update(chunk)
    return digest.hexdigest()


def record_files(record: Path) -> list:
    return sorted(path for path in record.rglob("*") if path.is_file())


def pack(records: list, out_dir: Path, tag: str) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = {"schema": SCHEMA, "tag": tag, "base_url": f"{BASE_URL}/{tag}", "records": []}
    for record in records:
        run = record.name
        files = record_files(record)
        print(f"pack {run}: {len(files)} files, {sum(path.stat().st_size for path in files)} bytes", flush=True)
        writer = PartWriter(out_dir, f"{tag}-{run}")
        # A plain tar, the owner and the times left out: the same record packs to the same bytes on any host.
        with tarfile.open(fileobj=writer, mode="w|", format=tarfile.PAX_FORMAT) as archive:
            for path in files:
                member = archive.gettarinfo(str(path), arcname=str(path.relative_to(record)))
                member.uid = member.gid = 0
                member.uname = member.gname = ""
                member.mtime = 0
                member.mode = 0o644
                with path.open("rb") as file:
                    archive.addfile(member, file)
                print(f"pack {run}: {member.name} done", flush=True)
        manifest["records"].append(
            {
                "run": run,
                "parts": writer.close(),
                "files": [
                    {
                        "path": str(path.relative_to(record)),
                        "size_bytes": path.stat().st_size,
                        "sha256": file_digest(path),
                    }
                    for path in files
                ],
            }
        )
    (out_dir / MANIFEST.name).write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"pack: manifest {out_dir / MANIFEST.name}")


def verify_record(record: dict, directory: Path) -> bool:
    good = True
    for entry in record["files"]:
        path = directory / record["run"] / entry["path"]
        if not path.is_file():
            print(f"FAIL {path}: missing")
            good = False
        elif path.stat().st_size != entry["size_bytes"] or file_digest(path) != entry["sha256"]:
            print(f"FAIL {path}: size or SHA-256 differs from the manifest")
            good = False
        else:
            print(f"OK   {path}")
    return good


def part_path(part: dict, base_url: str, cache: Path) -> Path:
    """The part in the cache, downloaded when it is not there or not whole; its SHA-256 is checked either way."""
    path = cache / part["name"]
    if not path.is_file() or path.stat().st_size != part["size_bytes"]:
        url = f"{base_url}/{part['name']}"
        print(f"fetch {url} ({part['size_bytes']} bytes)", flush=True)
        with urllib.request.urlopen(url) as response, path.open("wb") as file:  # noqa: S310 (an https release URL)
            while chunk := response.read(CHUNK_BYTES):
                file.write(chunk)
    if file_digest(path) != part["sha256"]:
        path.unlink()
        raise SystemExit(f"FAIL {part['name']}: SHA-256 differs from the manifest")
    return path


class PartReader:
    """The parts of one record read as one stream."""

    def __init__(self, paths: list) -> None:
        self.paths, self.file = list(paths), None

    def read(self, size: int) -> bytes:
        while True:
            if self.file is None:
                if not self.paths:
                    return b""
                self.file = self.paths.pop(0).open("rb")
            data = self.file.read(size)
            if data:
                return data
            self.file.close()
            self.file = None


def fetch(manifest: dict, dest: Path, cache: Path) -> bool:
    dest.mkdir(parents=True, exist_ok=True)
    cache.mkdir(parents=True, exist_ok=True)
    good = True
    for record in manifest["records"]:
        paths = [part_path(part, manifest["base_url"], cache) for part in record["parts"]]
        with tarfile.open(fileobj=PartReader(paths), mode="r|") as archive:
            archive.extractall(dest / record["run"], filter="data")
        good = verify_record(record, dest) and good
    return good


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--manifest", type=Path, default=MANIFEST)
    commands = parser.add_subparsers(dest="command", required=True)
    pack_parser = commands.add_parser("pack")
    pack_parser.add_argument("records", type=Path, nargs="+")
    pack_parser.add_argument("--out", type=Path, required=True)
    pack_parser.add_argument("--tag", default="replay-bags-v1")
    fetch_parser = commands.add_parser("fetch")
    fetch_parser.add_argument("--dest", type=Path, required=True)
    fetch_parser.add_argument("--cache", type=Path)
    verify_parser = commands.add_parser("verify")
    verify_parser.add_argument("--dir", type=Path, required=True)
    arguments = parser.parse_args()
    if arguments.command == "pack":
        pack(arguments.records, arguments.out, arguments.tag)
        return 0
    manifest = json.loads(arguments.manifest.read_text())
    if arguments.command == "fetch":
        good = fetch(manifest, arguments.dest, arguments.cache or arguments.dest / ".parts")
    else:
        good = all([verify_record(record, arguments.dir) for record in manifest["records"]])
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
