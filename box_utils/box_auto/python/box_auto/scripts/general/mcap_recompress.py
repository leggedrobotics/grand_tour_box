#!/usr/bin/env python3
"""Recompress every .mcap file in a folder at a higher zstd level; every message stays byte for byte the same.

  python3 mcap_recompress.py <folder> [--level 22] [--threads N] [--force] [--json]

Each file is rewritten chunk by chunk: a chunk's records are decompressed (and their CRC checked) and compressed again
at --level, several chunks at once on --threads threads (zstd works outside Python's lock); the bytes inside every
chunk and every message index stay exactly as they were, only the compressed chunk data and the file offsets in the
index change. A chunk that does not get smaller keeps its original bytes, so no file grows. The file records its level
in one MCAP metadata record, "grandtour_recompress" (zstd_level); a file already at that level or higher is skipped
(--force does it again).

A file is written to .<name>.partial next to it and replaces the original (atomic rename) only after the check: both
files read back completely (chunk CRCs checked), every message has the same channel, sequence, log time, publish time
and data bytes, schemas, channels, attachments, metadata and statistics agree, the summary CRC is right and every
index points at the right record. Any failure leaves the original untouched and removes the .partial.

zstd's levels run to 22. The "ultra" levels 20-22 gain most on inputs larger than an MCAP chunk (4 MiB), so here they
cost little more than 19. dubendorf_1 (2026-11-11, 16 threads, loaded machine), level 3 MCAPs from mcap_export:
  npc_depth_cameras      1377.3 MB -> 19: 928.4 MB in 174 s, 1.6 GB RAM | 22: 926.7 MB in 203 s, 2.3 GB RAM
  jetson_hdr_front_anon  1892.9 MB -> 19: 1889.1 MB in 47 s, 1.8 GB RAM | 22: 1889.1 MB in 36 s, 2.5 GB RAM
  all 36 files at 22: 31.7 GB -> 29.1 GB in 1464 s (68 GB inside the chunks), at most 2.6 GB RAM.
Only .mcap files below the folder are touched
(no links, nothing hidden), and never in RAW data (raw_guard). Progress: one line per file with sizes before/after;
--json prints one JSON object per line for the web explorer.
"""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import importlib.util
import io
import json
import os
from pathlib import Path
import signal
import struct
import sys
import threading
import time
import zlib

import zstandard
from mcap.data_stream import ReadDataStream, RecordBuilder
from mcap.opcode import Opcode
from mcap.reader import make_reader
from mcap.records import (Attachment, AttachmentIndex, Channel, Chunk, ChunkIndex, DataEnd, Footer, Header, Message,
                          MessageIndex, Metadata, MetadataIndex, Schema, Statistics, SummaryOffset)
from mcap.stream_reader import StreamReader

MAGIC = b"\x89MCAP0\r\n"
MAX_LEVEL = 22
DEFAULT_LEVEL = 22
MARK = "grandtour_recompress"  # the metadata record naming the level a file was recompressed at


def require_not_raw(path):
    """box_auto's RAW guard, loaded from its file (it needs only the standard library)."""
    spec = importlib.util.spec_from_file_location("raw_guard", Path(__file__).resolve().parents[2] / "utils" / "raw_guard.py")
    guard = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(guard)
    return guard.require_not_raw(path)


def default_threads():
    return max(1, min(16, (os.cpu_count() or 2) // 2))


def mcap_files(folder):
    """The .mcap files below folder: regular files only, no links, nothing hidden, nothing that resolves outside."""
    folder = Path(folder).resolve()
    found = []
    for path in sorted(folder.rglob("*.mcap")):
        relative = path.relative_to(folder)
        if any(part.startswith(".") for part in relative.parts) or path.is_symlink() or not path.is_file():
            continue
        if any(parent.is_symlink() for parent in path.parents if folder in parent.parents):
            continue
        if folder not in path.resolve().parents:
            continue
        found.append(path)
    return found


def describe(path):
    """dict(level=the level a previous run recorded or None, raw=bytes inside its chunks, chunks=number) from the
    file's summary; level and raw None when it has none."""
    try:
        with open(path, "rb") as stream:
            reader = make_reader(stream)
            summary = reader.get_summary()
            level = next((int(record.metadata.get("zstd_level", 0)) or None for record in reader.iter_metadata()
                          if record.name == MARK), None)
    except Exception:
        return dict(level=None, raw=None, chunks=None)
    chunks = summary.chunk_indexes if summary else []
    return dict(level=level, raw=sum(index.uncompressed_size for index in chunks) if chunks else None, chunks=len(chunks))


def recorded_level(path):
    """The level a previous run recorded in the file, or None."""
    return describe(path)["level"]


def _record_bytes(record):
    builder = RecordBuilder()
    record.write(builder)
    return builder.end()


class _Compressors(threading.local):
    def __init__(self, level):
        self.compressor = zstandard.ZstdCompressor(level=level)


def _decompress(chunk):
    if chunk.compression == "zstd":
        data = zstandard.ZstdDecompressor().decompress(chunk.data, max_output_size=chunk.uncompressed_size)
    elif chunk.compression == "lz4":
        import lz4.frame
        data = lz4.frame.decompress(chunk.data)
    elif chunk.compression == "":
        data = chunk.data
    else:
        raise ValueError(f"Unknown chunk compression {chunk.compression!r}")
    if len(data) != chunk.uncompressed_size:
        raise ValueError("Chunk size disagrees with its record")
    if chunk.uncompressed_crc and zlib.crc32(data) != chunk.uncompressed_crc:
        raise ValueError("Chunk CRC mismatch in the original file")
    return data


def _recompress(chunk, compressors):
    data = _decompress(chunk)
    packed = compressors.compressor.compress(data)
    if len(packed) >= len(chunk.data):
        return chunk  # not smaller: keep the original bytes
    return Chunk(compression="zstd", data=packed, message_start_time=chunk.message_start_time,
                 message_end_time=chunk.message_end_time, uncompressed_crc=chunk.uncompressed_crc or zlib.crc32(data),
                 uncompressed_size=chunk.uncompressed_size)


class _Out:
    """Output stream that counts its position and the CRC of what it wrote (the data section's, while it lasts)."""

    def __init__(self, stream):
        self.stream, self.position, self.crc = stream, 0, 0

    def write(self, data):
        self.stream.write(data)
        self.position += len(data)
        self.crc = zlib.crc32(data, self.crc)


def rewrite(source, target, level, threads, progress=None):
    """Write source's records to target with every chunk recompressed at level; returns the target's size."""
    compressors = _Compressors(level)
    with open(source, "rb") as reader, open(target, "wb") as raw, ThreadPoolExecutor(threads) as pool:
        records = StreamReader(reader, emit_chunks=True).records
        header = next(records)
        if not isinstance(header, Header):
            raise ValueError("Not an MCAP file (no header)")
        data_end, original_summary, footer = None, [], None
        pending = deque()  # [future, original chunk, message index records]
        chunk_indexes, attachment_indexes, metadata_indexes = [], [], []
        out = _Out(raw)
        out.write(MAGIC)
        out.write(_record_bytes(header))
        done_bytes = 0

        def write_chunk(entry):
            nonlocal done_bytes
            chunk, original, indexes = entry[0].result(), entry[1], entry[2]
            start = out.position
            data = _record_bytes(chunk)
            out.write(data)
            builder, offsets = RecordBuilder(), {}
            for index in indexes:
                offsets[index.channel_id] = out.position + builder.count
                index.write(builder)
            index_data = builder.end()
            out.write(index_data)
            chunk_indexes.append(ChunkIndex(
                message_start_time=chunk.message_start_time, message_end_time=chunk.message_end_time,
                chunk_start_offset=start, chunk_length=len(data), message_index_offsets=offsets,
                message_index_length=len(index_data), compression=chunk.compression, compressed_size=len(chunk.data),
                uncompressed_size=chunk.uncompressed_size))
            done_bytes += len(original.data)
            if progress:
                progress(done_bytes)

        def drain(everything):
            # The newest chunk may still get message index records: write it only when the next record has come.
            while len(pending) > (0 if everything else 1) and (everything or pending[0][0].done() or len(pending) > 2 * threads):
                write_chunk(pending.popleft())

        for record in records:
            if data_end is not None:
                if isinstance(record, Footer):
                    footer = record
                    break
                original_summary.append(record)
                continue
            if isinstance(record, Chunk):
                pending.append([pool.submit(_recompress, record, compressors), record, []])
                drain(False)
            elif isinstance(record, MessageIndex):
                if not pending:
                    raise ValueError("Message index without its chunk")
                pending[-1][2].append(record)
            elif isinstance(record, (Schema, Channel, Attachment, Metadata)):
                drain(True)
                if isinstance(record, Metadata) and record.name == MARK:
                    continue  # replaced by this run's record
                start = out.position
                data = _record_bytes(record)
                out.write(data)
                if isinstance(record, Attachment):
                    attachment_indexes.append(AttachmentIndex(
                        offset=start, length=len(data), log_time=record.log_time, create_time=record.create_time,
                        data_size=len(record.data), name=record.name, media_type=record.media_type))
                elif isinstance(record, Metadata):
                    metadata_indexes.append(MetadataIndex(offset=start, length=len(data), name=record.name))
            elif isinstance(record, DataEnd):
                drain(True)
                mark = Metadata(name=MARK, metadata={"zstd_level": str(level), "tool": "mcap_recompress.py",
                                                     "original_bytes": str(os.path.getsize(source))})
                start = out.position
                data = _record_bytes(mark)
                out.write(data)
                metadata_indexes.append(MetadataIndex(offset=start, length=len(data), name=MARK))
                data_end = record
            else:
                raise ValueError(f"Unexpected record in the data section: {type(record).__name__}")
        if data_end is None or footer is None:
            raise ValueError("Incomplete MCAP file (no data end or footer)")
        out.write(_record_bytes(DataEnd(data_section_crc=out.crc if data_end.data_section_crc else 0)))

        # Summary: the original groups in the original order, with this file's offsets.
        groups = [o.group_opcode for o in original_summary if isinstance(o, SummaryOffset)]
        if not groups:
            seen = []
            for record in original_summary:
                opcode = _OPCODES.get(type(record))
                if opcode is not None and opcode not in seen:
                    seen.append(opcode)
            groups = seen
        if Opcode.METADATA_INDEX not in groups:
            groups.append(Opcode.METADATA_INDEX)
        old_chunks = [r for r in original_summary if isinstance(r, ChunkIndex)]
        if old_chunks and len(old_chunks) != len(chunk_indexes):
            raise ValueError("Chunk count disagrees with the original chunk index")
        statistics = next((r for r in original_summary if isinstance(r, Statistics)), None)
        if statistics is not None:
            statistics.metadata_count = len(metadata_indexes)
        content = {
            Opcode.SCHEMA: [r for r in original_summary if isinstance(r, Schema)],
            Opcode.CHANNEL: [r for r in original_summary if isinstance(r, Channel)],
            Opcode.STATISTICS: [statistics] if statistics is not None else [],
            Opcode.CHUNK_INDEX: chunk_indexes,
            Opcode.ATTACHMENT_INDEX: attachment_indexes,
            Opcode.METADATA_INDEX: metadata_indexes,
        }
        summary_start = out.position
        builder, offsets = RecordBuilder(), []
        for opcode in groups:
            if opcode not in content:
                raise ValueError(f"Unexpected summary group {opcode}")
            group_start = builder.count
            for record in content[opcode]:
                record.write(builder)
            offsets.append(SummaryOffset(group_opcode=opcode, group_start=summary_start + group_start,
                                         group_length=builder.count - group_start))
        with_offsets = any(isinstance(r, SummaryOffset) for r in original_summary)
        summary_offset_start = summary_start + builder.count if with_offsets else 0
        if with_offsets:
            for offset in offsets:
                offset.write(builder)
        summary = builder.end()
        crc = 0
        if footer.summary_crc:
            crc = zlib.crc32(summary)
            crc = zlib.crc32(struct.pack("<BQQQ", Opcode.FOOTER, 20, summary_start, summary_offset_start), crc)
        out.write(summary)
        out.write(_record_bytes(Footer(summary_start=summary_start, summary_offset_start=summary_offset_start, summary_crc=crc)))
        out.write(MAGIC)
        raw.flush()
        os.fsync(raw.fileno())
    return os.path.getsize(target)


_OPCODES = {Schema: Opcode.SCHEMA, Channel: Opcode.CHANNEL, Statistics: Opcode.STATISTICS, ChunkIndex: Opcode.CHUNK_INDEX,
            AttachmentIndex: Opcode.ATTACHMENT_INDEX, MetadataIndex: Opcode.METADATA_INDEX}


def _record_at(stream, offset, length=None):
    stream.seek(offset)
    opcode, size = struct.unpack("<BQ", stream.read(9))
    if length is not None and length != 9 + size:
        raise ValueError("Index length disagrees with the record")
    return opcode, stream.read(size)


def _messages(path):
    """The data section's messages in file order, one chunk in memory at a time, every chunk CRC checked. (mcap's
    SeekingReader.iter_messages(log_time_order=False) queues every chunk of the file before the first message.)"""
    with open(path, "rb") as stream:
        for record in StreamReader(stream, validate_crcs=True).records:
            if isinstance(record, Message):
                yield record
            elif isinstance(record, DataEnd):
                return


def verify(source, target, level):
    """Raise unless target holds exactly source's messages, schemas, channels, attachments and metadata (see above)."""
    with open(source, "rb") as a_stream, open(target, "rb") as b_stream:
        a, b = make_reader(a_stream, validate_crcs=True), make_reader(b_stream, validate_crcs=True)
        if (a.get_header().profile, a.get_header().library) != (b.get_header().profile, b.get_header().library):
            raise ValueError("Header differs")
        sa, sb = a.get_summary(), b.get_summary()
        if {k: (s.name, s.encoding, s.data) for k, s in sa.schemas.items()} != {k: (s.name, s.encoding, s.data) for k, s in sb.schemas.items()}:
            raise ValueError("Schemas differ")
        if ({k: (c.topic, c.message_encoding, c.schema_id, c.metadata) for k, c in sa.channels.items()}
                != {k: (c.topic, c.message_encoding, c.schema_id, c.metadata) for k, c in sb.channels.items()}):
            raise ValueError("Channels differ")
        if (sa.statistics is None) != (sb.statistics is None):
            raise ValueError("Statistics missing")
        if sa.statistics is not None:
            for field in ("message_count", "schema_count", "channel_count", "attachment_count", "chunk_count",
                          "message_start_time", "message_end_time"):
                if getattr(sa.statistics, field) != getattr(sb.statistics, field):
                    raise ValueError(f"Statistics differ: {field}")
            if dict(sa.statistics.channel_message_counts) != dict(sb.statistics.channel_message_counts):
                raise ValueError("Statistics differ: channel message counts")
        count = 0
        a_messages, b_messages = _messages(source), _messages(target)
        for ma, mb in zip(a_messages, b_messages):
            if (ma.channel_id, ma.sequence, ma.log_time, ma.publish_time, ma.data) != (mb.channel_id, mb.sequence, mb.log_time, mb.publish_time, mb.data):
                raise ValueError(f"Message {count} differs ({sa.channels[ma.channel_id].topic})")
            count += 1
        if (next(a_messages, None) is not None or next(b_messages, None) is not None
                or (sa.statistics and count != sa.statistics.message_count)):
            raise ValueError(f"Message count differs: {count} compared")
        attachments = lambda reader: [(x.name, x.media_type, x.log_time, x.create_time, x.data) for x in reader.iter_attachments()]
        if attachments(a) != attachments(b):
            raise ValueError("Attachments differ")
        metadata_a = [(m.name, m.metadata) for m in a.iter_metadata() if m.name != MARK]
        metadata_b = [(m.name, m.metadata) for m in b.iter_metadata()]
        if (not metadata_b or metadata_b[:-1] != metadata_a or metadata_b[-1][0] != MARK
                or metadata_b[-1][1].get("zstd_level") != str(level)):
            raise ValueError("Metadata differ")
        # Every index entry points at the right record; message indexes are the original records, byte for byte.
        if len(sa.chunk_indexes) != len(sb.chunk_indexes):
            raise ValueError("Chunk indexes differ in number")
        for ia, ib in zip(sorted(sa.chunk_indexes, key=lambda i: i.chunk_start_offset), sorted(sb.chunk_indexes, key=lambda i: i.chunk_start_offset)):
            opcode, body = _record_at(b_stream, ib.chunk_start_offset, ib.chunk_length)
            chunk = Chunk.read(ReadDataStream(io.BytesIO(body))) if opcode == Opcode.CHUNK else None
            if chunk is None or (chunk.message_start_time, chunk.message_end_time, chunk.uncompressed_size, chunk.compression,
                                 len(chunk.data)) != (ib.message_start_time, ib.message_end_time, ib.uncompressed_size,
                                                      ib.compression, ib.compressed_size):
                raise ValueError("Chunk index disagrees with its chunk")
            if set(ia.message_index_offsets) != set(ib.message_index_offsets):
                raise ValueError("Message index channels differ")
            for channel, offset in ib.message_index_offsets.items():
                if _record_at(b_stream, offset) != _record_at(a_stream, ia.message_index_offsets[channel]):
                    raise ValueError("Message index differs")
            if (ia.message_start_time, ia.message_end_time, ia.uncompressed_size) != (ib.message_start_time, ib.message_end_time, ib.uncompressed_size):
                raise ValueError("Chunk index differs")
        for index in sb.metadata_indexes:
            if _record_at(b_stream, index.offset, index.length)[0] != Opcode.METADATA:
                raise ValueError("Metadata index points elsewhere")
        for index in sb.attachment_indexes:
            if _record_at(b_stream, index.offset, index.length)[0] != Opcode.ATTACHMENT:
                raise ValueError("Attachment index points elsewhere")
        # Summary CRC as the footer states it.
        b_stream.seek(-8 - 29, io.SEEK_END)
        opcode, body = struct.unpack("<BQ", b_stream.read(9))[0], b_stream.read(20)
        footer = Footer.read(ReadDataStream(io.BytesIO(body)))
        if opcode != Opcode.FOOTER:
            raise ValueError("No footer")
        if footer.summary_crc:
            b_stream.seek(footer.summary_start)
            summary = b_stream.read(os.path.getsize(target) - 8 - 29 - footer.summary_start)
            crc = zlib.crc32(struct.pack("<BQQQ", Opcode.FOOTER, 20, footer.summary_start, footer.summary_offset_start),
                             zlib.crc32(summary))
            if crc != footer.summary_crc:
                raise ValueError("Summary CRC mismatch")
    return count


def recompress_file(path, level, threads, emit, force=False):
    """Recompress one file in place (via .<name>.partial); returns its row (sizes, seconds, status)."""
    path = Path(path)
    before = path.stat()
    row = dict(name=path.name, path=str(path), before=before.st_size, after=before.st_size, seconds=0.0)
    previous = recorded_level(path)
    if previous is not None and previous >= level and not force:
        return dict(row, status="skipped", why=f"already at level {previous}")
    partial = path.with_name("." + path.name + f".{os.getpid()}.partial")  # never shared with another job
    started = time.monotonic()
    last = [0.0]

    def progress(done):
        if time.monotonic() - last[0] > 2:
            last[0] = time.monotonic()
            emit(dict(kind="progress", name=path.name, done=done))

    try:
        rewrite(path, partial, level, threads, progress)
        written = time.monotonic()
        messages = verify(path, partial, level)
        now = path.stat()
        if (now.st_size, now.st_mtime_ns) != (before.st_size, before.st_mtime_ns):
            raise ValueError("The original changed while it was recompressed; not replaced")
        os.replace(partial, path)
    finally:
        if partial.exists():
            partial.unlink()
    return dict(row, after=path.stat().st_size, messages=messages, seconds=round(time.monotonic() - started, 1),
                compress_seconds=round(written - started, 1), check_seconds=round(time.monotonic() - written, 1), status="done")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("folder", type=Path)
    parser.add_argument("--level", type=int, default=DEFAULT_LEVEL, choices=range(1, MAX_LEVEL + 1), metavar=f"1-{MAX_LEVEL}")
    parser.add_argument("--threads", type=int, default=default_threads(), help="chunks compressed at once")
    parser.add_argument("--force", action="store_true", help="also files already at this level")
    parser.add_argument("--json", action="store_true", help="one JSON object per line (for the web explorer)")
    args = parser.parse_args(argv)
    folder = Path(require_not_raw(args.folder))
    if not folder.is_dir() or folder.is_symlink():
        parser.error(f"Not a folder: {folder}")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))  # stop: remove the .partial, keep the originals

    def emit(event):
        if args.json:
            print(json.dumps(event), flush=True)
        elif event["kind"] == "file":
            r = event["row"]
            if r["status"] == "done":
                print(f"[{event['index']}/{event['files']}] {r['name']}: {r['before'] / 1e6:,.1f} MB -> {r['after'] / 1e6:,.1f} MB "
                      f"({r['after'] / max(r['before'], 1):.1%}), {r['messages']} messages identical, {r['seconds']:.0f} s "
                      f"({r['compress_seconds']:.0f} s compressing, {r['check_seconds']:.0f} s checking)", flush=True)
            else:
                print(f"[{event['index']}/{event['files']}] {r['name']}: {r['status']} ({r.get('why', '')})", flush=True)
        elif event["kind"] == "progress":
            print(f"  {event['name']}: {event['done'] / 1e6:,.0f} MB of chunks done", flush=True)
        elif event["kind"] in ("start", "done"):
            print(json.dumps(event), flush=True)

    files = mcap_files(folder)
    emit(dict(kind="start", folder=str(folder), files=len(files), bytes=sum(p.stat().st_size for p in files), level=args.level,
              threads=args.threads))
    rows, failed = [], 0
    for index, path in enumerate(files, 1):
        emit(dict(kind="begin", name=path.name, index=index, files=len(files), before=path.stat().st_size))
        try:
            row = recompress_file(path, args.level, args.threads, emit, args.force)
        except Exception as error:
            failed += 1
            row = dict(name=path.name, path=str(path), before=path.stat().st_size, after=path.stat().st_size, status="failed",
                       why=f"{type(error).__name__}: {error}")
        rows.append(row)
        emit(dict(kind="file", index=index, files=len(files), row=row))
    emit(dict(kind="done", files=len(files), done=sum(r["status"] == "done" for r in rows), failed=failed,
              skipped=sum(r["status"] == "skipped" for r in rows), before=sum(r["before"] for r in rows),
              after=sum(r["after"] for r in rows)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
