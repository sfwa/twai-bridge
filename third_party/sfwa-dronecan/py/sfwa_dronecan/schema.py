"""Binary schema blob, format version 4.  The layout is documented in c/core/dc_schema.c."""

import struct

from .dsdl import crc64we

HEADER_SIZE = 64
TYPE_SIZE = 16
FORMAT_VERSION = 4
FIELD_SIZE = 8
INDEX_SIZE = 6
TYPE_META_SIZE = 12
FIELD_META_SIZE = 4
FLAG_METADATA = 0x0001
FLAG_WIDE_INDEX = 0x0002     # field indices are u16
TF_NO_ID = 0x04              # type entry flags: no data type ID

CODE = {'bool': 1, 'uint': 2, 'int': 3, 'float': 4}
CODE_VOID, CODE_STRUCT = 5, 6
FF_TRUNCATED, FF_STATIC, FF_DYNAMIC, FF_TAO_ELIGIBLE = 0x01, 0x02, 0x04, 0x08
NO_NAME = 0xFFFFFFFF


class SchemaLimitError(Exception):
    pass


def select_types(ns, names=None):
    """The requested types plus everything they contain, in a stable order."""
    if names is None:
        return [ns.types[n] for n in sorted(ns.types)]
    chosen = {}

    def visit(t):
        if t.full_name in chosen:
            return
        chosen[t.full_name] = t
        for n in t.nested():
            visit(n)

    for n in names:
        if n not in ns.types:
            raise KeyError('unknown type %s' % n)
        visit(ns.types[n])
    return [chosen[n] for n in sorted(chosen)]


def field_entry(f, type_index):
    t = f.type
    flags, lbits, amax = 0, 0, 0
    if t.category == 'array':
        flags |= FF_STATIC if t.mode == 'static' else FF_DYNAMIC
        if t.mode == 'dynamic':
            lbits = t.length_bits()
            if t.tao_eligible():
                flags |= FF_TAO_ELIGIBLE
        amax = t.max_size
        t = t.element
    nested = 0
    if t.category == 'void':
        code, bits = CODE_VOID, t.bitlen
    elif t.category == 'compound':
        code, bits, nested = CODE_STRUCT, 0, type_index[t.full_name]
    else:
        code, bits = CODE[t.kind], t.bitlen
        if t.cast == 'truncated':
            flags |= FF_TRUNCATED
    return struct.pack('<BBBBHH', code, bits, flags, lbits, amax, nested)


def _check(what, value, limit):
    if value > limit:
        raise SchemaLimitError('%s is %d; the schema blob allows at most %d' % (what, value, limit))


def build(types, names=True, ids=True):
    """Return the blob for `types` (an ordered list of dsdl.Compound).

    `names` adds the metadata section: type signatures and type and field names, for tools.
    Firmware has the signatures as generated macros and needs neither.  `ids=False` leaves out
    data type IDs and their lookup index (for a runtime that addresses types by index and may
    hold several definitions of one ID)."""
    _check('type count', len(types), 0x3FFF)
    index_of = {t.full_name: i for i, t in enumerate(types)}
    strings = bytearray()
    string_at = {}

    def name(s):
        if s is None:
            return NO_NAME
        if s not in string_at:
            string_at[s] = len(strings)
            strings.extend(s.encode('ascii') + b'\0')
        return string_at[s]

    type_bytes, field_bytes = bytearray(), bytearray()
    type_meta, field_meta = bytearray(), bytearray()
    field_count = 0
    max_payload = 0
    for t in types:
        parts = dict(t.parts())
        req = parts.get('message') or parts.get('request')
        resp = parts.get('response')
        first = field_count
        counts, maxes, tags = [], [], []
        flags = 0
        for p_index, part in enumerate([req, resp]):
            if part is None:
                counts.append(0)
                maxes.append(0)
                tags.append(0)
                continue
            for f in part.fields:
                field_bytes += field_entry(f, index_of)
                field_meta += struct.pack('<I', name(f.name))
                field_count += 1
            _check('%s field count' % t.full_name, len(part.fields), 0xFF)
            _check('%s maximum size' % t.full_name, part.max_bytes(tao=False), 0xFFFF)
            counts.append(len(part.fields))
            maxes.append(part.max_bytes(tao=False))
            tags.append(part.tag_bits())
            if part.union:
                flags |= 1 << p_index
            max_payload = max(max_payload, maxes[-1])
        _check('total field count', field_count, 0xFFFF)
        _check('%s depth' % t.full_name, t.depth(), 0xFF)
        no_id = t.default_id is None or not ids
        dtid = 0 if no_id else t.default_id
        if no_id:
            flags |= TF_NO_ID          # every 16-bit value is a valid message ID, so a flag says "none"
        type_bytes += struct.pack('<HHHBBHHBBBB', dtid, t.crc_seed(), first, counts[0], counts[1], maxes[0], maxes[1],
                                  0 if t.kind == 'message' else 1, flags, tags[0] | (tags[1] << 4), t.depth())
        type_meta += struct.pack('<QI', t.data_type_signature(), name(t.full_name))

    index = sorted(((0 if t.kind == 'message' else 1, t.default_id, i) for i, t in enumerate(types)
                    if t.default_id is not None and ids))
    index_bytes = b''.join(struct.pack('<BBHH', k, 0, d, i) for k, d, i in index)

    # Fields repeat a few shapes: store each distinct 8-byte descriptor once, and per field its
    # number (one byte, or two when there are more than 256 descriptors).
    descs, slot, numbers = [], {}, []
    for i in range(0, len(field_bytes), FIELD_SIZE):
        d = bytes(field_bytes[i:i + FIELD_SIZE])
        if d not in slot:
            slot[d] = len(descs)
            descs.append(d)
        numbers.append(slot[d])
    wide = len(descs) > 0x100
    _check('distinct field descriptors', len(descs), 0x10000)
    field_index = struct.pack('<%dH' % len(numbers), *numbers) if wide else bytes(numbers)
    off_types = HEADER_SIZE
    off_index = off_types + len(type_bytes)
    off_fields = off_index + len(index_bytes)
    off_descs = off_fields + len(field_index)
    off_meta = off_descs + FIELD_SIZE * len(descs)
    body = bytes(type_bytes) + index_bytes + field_index + b''.join(descs)
    if names:
        body += bytes(type_meta) + bytes(field_meta) + bytes(strings)
    size = HEADER_SIZE + len(body)
    max_depth = max((t.depth() for t in types), default=1)
    flags = (FLAG_METADATA if names else 0) | (FLAG_WIDE_INDEX if wide else 0)
    header = struct.pack('<4sHHIHHQIIIIIIIIII', b'DCSB', FORMAT_VERSION, flags, size, len(types), max_depth,
                         crc64we(body), max_payload, off_types, off_index, len(index), off_fields, field_count,
                         off_meta if names else 0, len(strings) if names else 0, off_descs, len(descs))
    assert len(header) == HEADER_SIZE
    return header + body
