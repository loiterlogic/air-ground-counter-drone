"""Parallel batch archiving (.tar.zst + .sha256) and compact scoring-view builder."""

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import gzip
import hashlib
import multiprocessing
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


COMPACT_FILES = (
    "config/case.json",
    "metrics/runtime_receipt.json",
    "metrics/events.jsonl",
    "metrics/summary.json",
)


def file_sha256(path):
    with Path(path).open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def archive_one(run_dir, archive_dir, *, zstd_threads=2, zstd_level=3, skip_existing=True):
    """Archive one run directory into <archive_dir>/<run_id>.tar.zst + .sha256."""
    run_dir = Path(run_dir).resolve(strict=True)
    archive_dir = Path(archive_dir).resolve()
    run_id = run_dir.name
    archive = archive_dir / f"{run_id}.tar.zst"
    manifest = archive_dir / f"{run_id}.tar.zst.sha256"
    if skip_existing and archive.is_file() and manifest.is_file():
        expected, name = manifest.read_text().split(maxsplit=1)
        if name.strip() == archive.name and file_sha256(archive) == expected:
            return run_id, archive, "cached"

    tmp_archive = archive_dir / f".{run_id}.tar.zst.tmp.{os.getpid()}"
    try:
        subprocess.run(
            [
                "tar",
                "-I", f"zstd -T{int(zstd_threads)} -{int(zstd_level)}",
                "-cf", str(tmp_archive),
                "-C", str(run_dir.parent),
                run_id,
            ],
            check=True,
        )
        digest = file_sha256(tmp_archive)
        tmp_archive.replace(archive)
        manifest.write_text(f"{digest}  {archive.name}\n")
    finally:
        tmp_archive.unlink(missing_ok=True)
    return run_id, archive, "archived"


def restore_one(archive, output, *, skip_existing=True):
    """Verify .tar.zst checksum and build byte-exact compact scoring view for one run."""
    archive = Path(archive).resolve(strict=True)
    output = Path(output).resolve()
    manifest = archive.with_name(archive.name + ".sha256")
    expected, name = manifest.read_text().split(maxsplit=1)
    if name.strip() != archive.name or file_sha256(archive) != expected:
        raise ValueError(f"archive checksum mismatch: {archive}")
    run_id = archive.name.removesuffix(".tar.zst")
    destination = output / run_id
    if destination.exists():
        if skip_existing:
            return run_id, sum(p.stat().st_size for p in destination.rglob("*") if p.is_file()), "cached"
        raise FileExistsError(destination)

    with tempfile.TemporaryDirectory(prefix=".restore-", dir=output) as staging:
        temp = Path(staging)
        subprocess.run(["tar", "--zstd", "-xf", str(archive), "-C", staging], check=True)
        original = temp / run_id
        compact = temp / "compact"
        for relative in COMPACT_FILES:
            source = original / relative
            if relative.endswith("summary.json") and not source.is_file():
                continue
            target = compact / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)
        trace = original / "metrics/safety_trace.jsonl"
        compressed = compact / "metrics/safety_trace.jsonl.gz"
        with trace.open("rb") as raw, compressed.open("wb") as output_stream, \
                gzip.GzipFile(filename="", fileobj=output_stream, mode="wb", compresslevel=1, mtime=0) as dest:
            shutil.copyfileobj(raw, dest)
        with gzip.open(compressed, "rb") as decompressed:
            if hashlib.file_digest(decompressed, "sha256").hexdigest() != file_sha256(trace):
                raise ValueError(f"restored trace checksum mismatch: {run_id}")
        compact.rename(destination)
    return run_id, sum(p.stat().st_size for p in destination.rglob("*") if p.is_file()), "restored"


def _archive_worker(item):
    run_dir, archive_dir, zstd_threads, zstd_level, skip_existing = item
    return archive_one(
        run_dir, archive_dir,
        zstd_threads=zstd_threads, zstd_level=zstd_level, skip_existing=skip_existing,
    )


def _restore_worker(item):
    archive, view_dir, skip_existing = item
    return restore_one(archive, view_dir, skip_existing=skip_existing)


def run_batch(
    *,
    runs_dir=None,
    archive_dir,
    scoring_view=None,
    jobs=8,
    zstd_threads=2,
    zstd_level=3,
    skip_existing=True,
):
    archive_dir = Path(archive_dir).resolve()
    archive_dir.mkdir(parents=True, exist_ok=True)
    jobs = max(1, int(jobs))
    archives = []

    if runs_dir is not None:
        runs_root = Path(runs_dir).resolve(strict=True)
        run_dirs = sorted(p.parents[1] for p in runs_root.glob("*/config/case.json"))
        if not run_dirs:
            raise ValueError(f"no run directories found in {runs_root}")
        tasks = [(rd, archive_dir, zstd_threads, zstd_level, skip_existing) for rd in run_dirs]
        mp_ctx = multiprocessing.get_context("spawn")
        with ProcessPoolExecutor(max_workers=jobs, mp_context=mp_ctx) as pool:
            futs = [pool.submit(_archive_worker, task) for task in tasks]
            for fut in as_completed(futs):
                run_id, archive_path, status = fut.result()
                archives.append(archive_path)
                print(f"[archive:{status}] {run_id}", flush=True)
        archives.sort()
    else:
        archives = sorted(archive_dir.glob("*.tar.zst"))
        if not archives:
            raise ValueError(f"no .tar.zst archives found in {archive_dir}")

    restored = []
    if scoring_view is not None:
        view_dir = Path(scoring_view).resolve()
        view_dir.mkdir(parents=True, exist_ok=True)
        tasks = [(arc, view_dir, skip_existing) for arc in archives]
        mp_ctx = multiprocessing.get_context("spawn")
        with ProcessPoolExecutor(max_workers=jobs, mp_context=mp_ctx) as pool:
            futs = [pool.submit(_restore_worker, task) for task in tasks]
            for fut in as_completed(futs):
                run_id, nbytes, status = fut.result()
                restored.append((run_id, nbytes, status))
                print(f"[restore:{status}] {run_id} compact_bytes={nbytes}", flush=True)
    return archives, restored


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs-dir", type=Path, default=None,
                        help="Raw batch runs directory to archive (omit to restore existing archives only)")
    parser.add_argument("--archive-dir", type=Path, required=True,
                        help="Directory containing (or receiving) <run_id>.tar.zst and .sha256 files")
    parser.add_argument("--scoring-view", type=Path, default=None,
                        help="Optional output directory for compact scoring view")
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 4),
                        help="Parallel worker processes (default: min(8, cpu_count))")
    parser.add_argument("--zstd-threads", type=int, default=2,
                        help="zstd threads per tar archive worker (default: 2)")
    parser.add_argument("--zstd-level", type=int, default=3,
                        help="zstd compression level (default: 3)")
    parser.add_argument("--no-skip-existing", action="store_true",
                        help="Fail or overwrite instead of reusing already-verified outputs")
    args = parser.parse_args()
    run_batch(
        runs_dir=args.runs_dir,
        archive_dir=args.archive_dir,
        scoring_view=args.scoring_view,
        jobs=args.jobs,
        zstd_threads=args.zstd_threads,
        zstd_level=args.zstd_level,
        skip_existing=not args.no_skip_existing,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
