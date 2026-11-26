"""Sequential, read-only ROS1 v2 timestamp scan using the pinned rosbags parser.

Reader.open() builds sorted message indexes by seeking through every chunk. This
check needs physical record order instead. Read connection definitions from the
footer, then stream chunks once; never reindex or rewrite a recording.
"""
from io import BytesIO


def footer(path):
    """Topics, message types and counts, and the time span of each non-empty chunk, from the bag index only."""
    from rosbags.rosbag1 import Reader
    from rosbags.rosbag1.reader import Header, RecordType
    parser = Reader(path)
    with path.open('rb') as source:
        parser.bio = source
        if source.readline() != b'#ROSBAG V2.0\n':
            raise ValueError('Expected a ROS1 v2 recording')
        header = Header.read(source, RecordType.BAGHEADER)
        index = header.get_uint64('index_pos')
        if index == 0:
            raise ValueError('Recording is unindexed/unfinalized; no automatic repair is performed')
        if index > path.stat().st_size:
            raise ValueError('Truncated ROS1 index')
        source.seek(index)
        connections = {connection.id: connection for connection in (parser.read_connection() for _ in range(header.get_uint32('conn_count')))}
        counts, chunks = {}, []
        for _ in range(header.get_uint32('chunk_count')):
            info = parser.read_chunk_info()
            for connection, count in info.connection_counts.items():
                counts[connection] = counts.get(connection, 0) + count
            if sum(info.connection_counts.values()):
                chunks.append((info.start_time, info.end_time))
    topics = {}
    for identifier, connection in connections.items():
        msgtype, total = topics.get(connection.topic, (connection.msgtype, 0))
        topics[connection.topic] = (msgtype, total + counts.get(identifier, 0))
    return dict(topics=topics, chunks=chunks)


def messages(path, selected_topic, check_cancel=lambda: None, progress=lambda position: None):
    from rosbags.rosbag1 import Reader
    from rosbags.rosbag1.reader import (
        Header, RecordType, read_bytes, read_uint32, bz2_decompress, lz4_decompress,
    )
    parser = Reader(path)
    with path.open('rb') as source:
        parser.bio = source
        if source.readline() != b'#ROSBAG V2.0\n':
            raise ValueError('Expected a ROS1 v2 recording')
        header = Header.read(source, RecordType.BAGHEADER)
        if 'encryptor' in header and header.get_string('encryptor'):
            raise ValueError('Encrypted ROS1 input cannot be checked by this reader')
        index = header.get_uint64('index_pos')
        expected_chunks = header.get_uint32('chunk_count')
        count = header.get_uint32('conn_count')
        if index == 0:
            raise ValueError('Recording is unindexed/unfinalized; no automatic repair is performed')
        if index > path.stat().st_size:
            raise ValueError('Truncated ROS1 index')
        padding = read_uint32(source)
        source.seek(padding, 1)
        data_start = source.tell()
        source.seek(index)
        connections = {connection.id: connection for connection in (parser.read_connection() for _ in range(count))}
        source.seek(data_start)
        chunks = 0
        while source.tell() < index:
            check_cancel()
            outer = Header.read(source)
            op = outer.get_uint8('op')
            length = read_uint32(source)
            if source.tell() + length > index:
                raise ValueError('ROS1 record extends past its data section')
            if op != RecordType.CHUNK:
                if op not in (RecordType.IDXDATA, RecordType.CONNECTION):
                    raise ValueError('Unexpected record in ROS1 data section')
                source.seek(length, 1)
                continue
            chunks += 1
            size = outer.get_uint32('size')
            if max(length, size) > 512 * 1024**2:
                raise ValueError('Chunk exceeds the bounded 512 MiB reader limit; not fully checked')
            codec = outer.get_string('compression')
            compressed = read_bytes(source, length)
            if codec == 'none':
                raw = compressed
            elif codec == 'bz2':
                raw = bz2_decompress(compressed)
            elif codec == 'lz4':
                raw = lz4_decompress(compressed)
            else:
                raise ValueError('Unsupported ROS1 compression: ' + codec)
            if len(raw) != size:
                raise ValueError('ROS1 chunk size does not match decompressed data')
            with BytesIO(raw) as chunk:
                while chunk.tell() < len(raw):
                    check_cancel()
                    record = Header.read(chunk)
                    op = record.get_uint8('op')
                    data = read_bytes(chunk, read_uint32(chunk))
                    if op == RecordType.CONNECTION:
                        continue
                    if op != RecordType.MSGDATA:
                        raise ValueError('Unexpected record inside ROS1 chunk')
                    connection = connections.get(record.get_uint32('conn'))
                    if connection is None:
                        raise ValueError('ROS1 message refers to an unknown connection')
                    if selected_topic(connection.topic):
                        yield connection, record.get_time('time'), data
            # Report after processing this chunk, not after the initial footer
            # seek: that seek is metadata lookup, not a completed data scan.
            progress(source.tell())
        if chunks != expected_chunks:
            raise ValueError(f'ROS1 chunk count mismatch: read {chunks}, expected {expected_chunks}')
