"""DSDL v0 frontend: parsing, validation, bit lengths and signatures.

Implements chapter 3 of the DroneCAN specification plus the rules the design
doc adopts where the spec is silent.  Standard library only.

Usage:
    ns = load([path_to_root_namespace, ...])   # raises DsdlError on any problem
    t = ns.types['uavcan.protocol.NodeStatus']
    t.data_type_signature(), t.request.max_bitlen(tao=True), ...
"""

import os
import re

__all__ = ['DsdlError', 'Primitive', 'Void', 'Array', 'Compound', 'Part', 'Field', 'Constant',
           'Namespace', 'load', 'bits_for', 'crc64we', 'crc16_ccitt_false']

MASK64 = 0xFFFFFFFFFFFFFFFF
CRC64_POLY = 0x42F0E1EBA9EA3693
MAX_FULL_NAME = 80
NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')


class DsdlError(Exception):
    def __init__(self, message, path=None, line=None):
        self.path, self.line = path, line
        where = ''
        if path:
            where = '%s:%s: ' % (path, line) if line else '%s: ' % path
        super().__init__(where + message)


# ---------------------------------------------------------------------------
# Hashing

def crc64we(data, crc=None):
    """CRC-64-WE as chapter 3 defines it; `crc` continues a previous value."""
    c = MASK64 if crc is None else (crc ^ MASK64)
    for b in data:
        c ^= (b << 56) & MASK64
        for _ in range(8):
            c = ((c << 1) & MASK64) ^ CRC64_POLY if c & (1 << 63) else (c << 1) & MASK64
    return c ^ MASK64


def extend_signature(current, value):
    """Chapter 3 hash extension: feed `value` then the saved hash, both LSB first."""
    crc = crc64we(value.to_bytes(8, 'little'), current)
    return crc64we(current.to_bytes(8, 'little'), crc)


def crc16_ccitt_false(data, crc=0xFFFF):
    """Transfer CRC (chapter 4.1): CRC-16-CCITT-FALSE, no output XOR, so it can be resumed."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def bits_for(n):
    """Smallest b with 2**b >= n, in exact integer arithmetic."""
    b = 0
    while (1 << b) < n:
        b += 1
    return b


# ---------------------------------------------------------------------------
# Types

class Primitive:
    category = 'primitive'

    def __init__(self, kind, bitlen, cast):
        self.kind, self.bitlen, self.cast = kind, bitlen, cast     # kind: bool uint int float

    def normalized(self):
        name = 'bool' if self.kind == 'bool' else '%s%d' % (self.kind, self.bitlen)
        return '%s %s' % (self.cast, name)

    def min_bitlen(self):
        return self.bitlen

    def max_bitlen(self, tao=False):
        return self.bitlen

    def value_range(self):
        if self.kind == 'bool':
            return (0, 1)
        if self.kind == 'uint':
            return (0, (1 << self.bitlen) - 1)
        if self.kind == 'int':
            return (-(1 << (self.bitlen - 1)), (1 << (self.bitlen - 1)) - 1)
        return {16: (-65504.0, 65504.0), 32: (-3.4028234663852886e38, 3.4028234663852886e38),
                64: (-1.7976931348623157e308, 1.7976931348623157e308)}[self.bitlen]

    def __repr__(self):
        return self.normalized()


class Void:
    category = 'void'

    def __init__(self, bitlen):
        self.bitlen = bitlen

    def normalized(self):
        return 'void%d' % self.bitlen

    def min_bitlen(self):
        return self.bitlen

    def max_bitlen(self, tao=False):
        return self.bitlen


class Array:
    category = 'array'

    def __init__(self, element, mode, max_size):
        self.element, self.mode, self.max_size = element, mode, max_size  # mode: static or dynamic

    def normalized(self):
        el = self.element.normalized() if self.element.category == 'primitive' else self.element.full_name
        return ('%s[<=%d]' if self.mode == 'dynamic' else '%s[%d]') % (el, self.max_size)

    def length_bits(self):
        return bits_for(self.max_size + 1)

    def tao_eligible(self):
        """Whether TAO may drop this array's length field (when it is in tail position)."""
        return self.mode == 'dynamic' and self.element.min_bitlen() >= 8

    def min_bitlen(self):
        # Chapter 3's notion: a dynamic array counts as zero bits (examples E and X).
        return self.max_size * self.element.min_bitlen() if self.mode == 'static' else 0

    def max_bitlen(self, tao=False):
        el = self.element.max_bitlen(False)
        if self.mode == 'dynamic' and not (tao and self.tao_eligible()):
            return self.length_bits() + self.max_size * el
        if self.mode == 'static' and self.max_size and self.element.category == 'compound':
            return (self.max_size - 1) * el + self.element.max_bitlen(tao)
        return self.max_size * el


class Field:
    def __init__(self, type_, name, line):
        self.type, self.name, self.line = type_, name, line


class Constant:
    def __init__(self, type_, name, value, text, line):
        self.type, self.name, self.value, self.text, self.line = type_, name, value, text, line


class Part:
    """A message body, or one half of a service."""

    def __init__(self):
        self.fields, self.constants, self.union = [], [], False

    def tag_bits(self):
        return bits_for(len(self.fields)) if self.union else 0

    def min_bitlen(self):
        if self.union:
            return self.tag_bits() + min(f.type.min_bitlen() for f in self.fields)
        return sum(f.type.min_bitlen() for f in self.fields)

    def max_bitlen(self, tao=False):
        if not self.fields:
            return 0
        if self.union:
            return self.tag_bits() + max(f.type.max_bitlen(tao) for f in self.fields)
        last = len(self.fields) - 1
        return sum(f.type.max_bitlen(tao and i == last) for i, f in enumerate(self.fields))

    def max_bytes(self, tao=False):
        return (self.max_bitlen(tao) + 7) // 8


class Compound:
    category = 'compound'

    def __init__(self, full_name, kind, default_id, path):
        self.full_name, self.kind, self.default_id, self.path = full_name, kind, default_id, path
        self.request, self.response = Part(), Part()
        self.override_signature = None

    @property
    def namespace(self):
        return self.full_name.rsplit('.', 1)[0]

    @property
    def short_name(self):
        return self.full_name.rsplit('.', 1)[1]

    @property
    def body(self):
        return self.request

    def parts(self):
        return [('request', self.request), ('response', self.response)] if self.kind == 'service' \
            else [('message', self.request)]

    def min_bitlen(self):
        return self.request.min_bitlen()

    def max_bitlen(self, tao=False):
        return self.request.max_bitlen(tao)

    def normalized_definition(self):
        lines = [self.full_name]
        for idx, (_, part) in enumerate(self.parts()):
            if idx:
                lines.append('---')
            if part.union:
                lines.append('@union')
            for f in part.fields:
                if f.type.category == 'void':
                    lines.append(f.type.normalized())
                elif f.type.category == 'compound':
                    lines.append('%s %s' % (f.type.full_name, f.name))
                else:
                    lines.append('%s %s' % (f.type.normalized(), f.name))
        return '\n'.join(lines)

    def dsdl_signature(self):
        return crc64we(self.normalized_definition().encode('ascii'))

    def nested(self):
        out = []
        for _, part in self.parts():
            for f in part.fields:
                t = f.type.element if f.type.category == 'array' else f.type
                if t.category == 'compound':
                    out.append(t)
        return out

    def computed_signature(self):
        value = self.dsdl_signature()
        for t in self.nested():
            value = extend_signature(value, t.data_type_signature())
        return value

    def data_type_signature(self):
        """The signature on the wire.  OVERRIDE_SIGNATURE (not in the spec) replaces it."""
        if self.override_signature is not None:
            return self.override_signature
        return self.computed_signature()

    def crc_seed(self):
        """Transfer CRC state after the 8 signature bytes; multi-frame CRCs resume from it."""
        return crc16_ccitt_false(self.data_type_signature().to_bytes(8, 'little'))

    def depth(self):
        """Interpreter stack frames needed for this type (structure frames plus array frames)."""
        best = 1
        for _, part in self.parts():
            for f in part.fields:
                t = f.type
                if t.category == 'compound':
                    best = max(best, 1 + t.depth())
                elif t.category == 'array' and t.element.category == 'compound':
                    best = max(best, 2 + t.element.depth())
        return best

    def __repr__(self):
        return self.full_name


# ---------------------------------------------------------------------------
# Constant initializers (chapter 3, "Constant definition")

INT_RE = re.compile(r'^([+-]?)(0|[1-9][0-9]*|0x[0-9A-Fa-f]+|0b[01]+|0o[0-7]+)$')
FLOAT_RE = re.compile(r'^[+-]?(([0-9]+\.[0-9]*|\.[0-9]+)([eE][+-]?[0-9]+)?|[0-9]+[eE][+-]?[0-9]+)$')
CHAR_RE = re.compile(r"^'(\\x[0-9A-Fa-f]{2}|\\[nrt0\\'\"]|[ -~])'$")
ESCAPES = {'n': 10, 'r': 13, 't': 9, '0': 0, '\\': 92, "'": 39, '"': 34}
CHAR_LITERAL_RE = re.compile(r"'(\\x[0-9A-Fa-f]{2}|\\[nrt0\\'\"]|[ -~])'")


def strip_comment(line):
    """The line up to its comment: a '#' starts one except inside a character literal ('#')."""
    i = 0
    while i < len(line):
        if line[i] == "'":
            m = CHAR_LITERAL_RE.match(line, i)
            if m:
                i = m.end()
                continue
        elif line[i] == '#':
            return line[:i]
        i += 1
    return line


def parse_literal(text):
    t = text.strip()
    if t in ('true', 'false'):
        return t == 'true'
    m = INT_RE.match(t)
    if m:
        sign = -1 if m.group(1) == '-' else 1
        body = m.group(2)
        base = 16 if body.startswith('0x') else 2 if body.startswith('0b') else 8 if body.startswith('0o') else 10
        return sign * int(body[2:] if base != 10 else body, base)
    if FLOAT_RE.match(t):
        return float(t)
    m = CHAR_RE.match(t)
    if m:
        s = m.group(1)
        if s.startswith('\\x'):
            return int(s[2:], 16)
        if s.startswith('\\'):
            return ESCAPES[s[1]]
        return ord(s)
    raise ValueError('not a literal allowed by chapter 3: %r' % text)


def check_constant(ptype, value):
    if ptype.kind == 'bool':
        if isinstance(value, bool) or value in (0, 1):
            return bool(value)
        raise ValueError('%r is not a bool' % (value,))
    if isinstance(value, bool):
        raise ValueError('bool literal for a %s constant' % ptype.normalized())
    if ptype.kind in ('uint', 'int'):
        if isinstance(value, float):
            if value != int(value):
                raise ValueError('%r loses its fraction in %s' % (value, ptype.normalized()))
            value = int(value)
        lo, hi = ptype.value_range()
        if not lo <= value <= hi:
            raise ValueError('%d does not fit %s' % (value, ptype.normalized()))
        return value
    lo, hi = ptype.value_range()
    if not lo <= float(value) <= hi:
        raise ValueError('%r overflows %s' % (value, ptype.normalized()))
    return float(value)


# ---------------------------------------------------------------------------
# Parser

PRIM_RE = re.compile(r'^(bool|uint([0-9]+)|int([0-9]+)|float([0-9]+)|void([0-9]+))$')
ARRAY_RE = re.compile(r'^([^\[\]]+)\[(<=|<)?([^\[\]<=]+)\]$')     # size: any integer literal (chapter 3)


class Namespace:
    """All definitions found under a set of root namespace directories."""

    def __init__(self):
        self.types = {}            # full name -> Compound
        self._files = {}           # full name -> (path, default id)
        self._parsing = set()
        self.warnings = []

    def add_root(self, root):
        root = os.path.abspath(root)
        if not os.path.isdir(root):
            raise DsdlError('not a directory', root)
        base = os.path.dirname(root)
        for dirpath, dirs, files in os.walk(root):
            dirs[:] = sorted(d for d in dirs if not d.startswith('.'))     # skip hidden directories
            rel = os.path.relpath(dirpath, base).split(os.sep)
            for comp in rel:
                if not NAME_RE.match(comp):
                    raise DsdlError('invalid namespace name %r' % comp, dirpath)
            for fn in sorted(files):
                if not fn.endswith('.uavcan'):
                    continue
                path = os.path.join(dirpath, fn)
                stem = fn[:-len('.uavcan')].split('.')
                if len(stem) == 2 and stem[0].isdigit():
                    dtid, short = int(stem[0]), stem[1]
                elif len(stem) == 1:
                    dtid, short = None, stem[0]
                else:
                    raise DsdlError('file name must be [ID.]Name.uavcan', path)
                if not NAME_RE.match(short):
                    raise DsdlError('invalid type name %r' % short, path)
                full = '.'.join(rel + [short])
                if len(full) > MAX_FULL_NAME:
                    raise DsdlError('full name longer than %d characters' % MAX_FULL_NAME, path)
                if full in self._files:
                    raise DsdlError('%s is also defined in %s' % (full, self._files[full][0]), path)
                self._files[full] = (path, dtid)

    def parse_all(self):
        for name in sorted(self._files):
            self.get(name)
        self._validate_ids()
        lowered = {}
        for name in self.types:
            other = lowered.setdefault(name.lower(), name)
            if other != name:
                self.warnings.append('%s and %s differ only in case' % (other, name))
        return self

    def get(self, full_name, path=None, line=None):
        if full_name in self.types:
            return self.types[full_name]
        if full_name not in self._files:
            raise DsdlError('unknown type %s' % full_name, path, line)
        if full_name in self._parsing:
            raise DsdlError('recursive definition through %s' % full_name, path, line)
        self._parsing.add(full_name)
        fpath, dtid = self._files[full_name]
        t = self._parse(full_name, fpath, dtid)
        self._parsing.discard(full_name)
        self.types[full_name] = t
        return t

    def _validate_ids(self):
        seen = {}
        for t in self.types.values():
            if t.default_id is None:
                continue
            limit = 0xFFFF if t.kind == 'message' else 0xFF
            if t.default_id > limit:
                raise DsdlError('%s ID %d is out of range 0..%d' % (t.kind, t.default_id, limit), t.path)
            key = (t.kind, t.default_id)
            if key in seen:
                raise DsdlError('%s ID %d is also used by %s' % (t.kind, t.default_id, seen[key].full_name), t.path)
            seen[key] = t

    def _type(self, token, cast, ns, path, line):
        m = ARRAY_RE.match(token)
        if m:
            base, op, spec = m.group(1), m.group(2), m.group(3)
            if not INT_RE.match(spec):
                raise DsdlError('array size %r is not an integer literal' % spec, path, line)
            n = parse_literal(spec)
            el = self._type(base, cast, ns, path, line)
            if el.category in ('void', 'array'):
                raise DsdlError('arrays of %s are not allowed' % el.category, path, line)
            size = n - 1 if op == '<' else n
            if size < 1:
                raise DsdlError('array maximum size must be at least 1', path, line)
            if size > 0xFFFF:
                raise DsdlError('array maximum size %d is above 65535' % size, path, line)
            return Array(el, 'static' if op is None else 'dynamic', size)
        if '[' in token or ']' in token:
            raise DsdlError('malformed array declaration %r' % token, path, line)
        m = PRIM_RE.match(token)
        if m:
            if token.startswith('void'):
                if cast:
                    raise DsdlError('void fields cannot have a cast mode', path, line)
                n = int(m.group(5))
                if not 1 <= n <= 64:
                    raise DsdlError('void length must be 1 to 64', path, line)
                return Void(n)
            cast = cast or 'saturated'
            if token == 'bool':
                return Primitive('bool', 1, cast)
            if m.group(2) is not None or m.group(3) is not None:
                kind = 'uint' if token.startswith('uint') else 'int'
                n = int(m.group(2) or m.group(3))
                if not 2 <= n <= 64:
                    raise DsdlError('%s length must be 2 to 64' % kind, path, line)
                return Primitive(kind, n, cast)
            n = int(m.group(4))
            if n not in (16, 32, 64):
                raise DsdlError('float length must be 16, 32 or 64', path, line)
            return Primitive('float', n, cast)
        if cast:
            raise DsdlError('a nested type cannot have a cast mode', path, line)
        parts = token.split('.')
        if any(not NAME_RE.match(p) for p in parts):
            raise DsdlError('invalid type name %r' % token, path, line)
        full = token if '.' in token else ns + '.' + token
        t = self.get(full, path, line)
        if t.kind != 'message':
            raise DsdlError('service %s cannot be nested' % full, path, line)
        return t

    def _parse(self, full_name, path, dtid):
        ns = full_name.rsplit('.', 1)[0]
        try:
            with open(path, 'rb') as f:
                raw = f.read()
            text = raw.decode('ascii')
        except UnicodeDecodeError:
            raise DsdlError('definition is not ASCII', path)
        t = Compound(full_name, 'message', dtid, path)
        part = t.request
        names = set()
        for lineno, rawline in enumerate(text.splitlines(), 1):
            line = strip_comment(rawline).strip()
            if not line:
                continue
            if line == '---':
                if t.kind == 'service':
                    raise DsdlError('second service response marker', path, lineno)
                t.kind, part, names = 'service', t.response, set()
                continue
            tokens = line.split()
            if tokens[0].startswith('@'):
                if tokens == ['@union']:
                    if part.fields or part.constants or part.union:
                        raise DsdlError('@union must come before the first attribute', path, lineno)
                    part.union = True
                    continue
                raise DsdlError('unknown directive %s' % tokens[0], path, lineno)
            if tokens[0] == 'OVERRIDE_SIGNATURE':
                # Not in the specification; used by vendor types in the DSDL repository.
                if len(tokens) != 2:
                    raise DsdlError('OVERRIDE_SIGNATURE takes one hexadecimal value', path, lineno)
                try:
                    sig = int(tokens[1], 16)
                except ValueError:
                    raise DsdlError('bad OVERRIDE_SIGNATURE value', path, lineno)
                if not 0 <= sig <= MASK64:      # masking would make a typo another type's signature
                    raise DsdlError('OVERRIDE_SIGNATURE %s is outside 0..2^64-1' % tokens[1], path, lineno)
                t.override_signature = sig
                continue
            if '=' in re.sub(r'\[[^\]]*\]', '', line):
                lhs, rhs = line.split('=', 1)
                ltok = lhs.split()
                cast = None
                if ltok and ltok[0] in ('saturated', 'truncated'):
                    cast, ltok = ltok[0], ltok[1:]
                if len(ltok) != 2:
                    raise DsdlError('constant must be "[cast] type NAME = value"', path, lineno)
                ctype = self._type(ltok[0], cast, ns, path, lineno)
                if ctype.category != 'primitive':
                    raise DsdlError('constants must be primitive scalars', path, lineno)
                cname = ltok[1]
                if not NAME_RE.match(cname):
                    raise DsdlError('invalid constant name %r' % cname, path, lineno)
                if cname in names:
                    raise DsdlError('duplicate attribute name %s' % cname, path, lineno)
                names.add(cname)
                try:
                    value = check_constant(ctype, parse_literal(rhs))
                except ValueError as ex:
                    raise DsdlError(str(ex), path, lineno)
                part.constants.append(Constant(ctype, cname, value, rhs.strip(), lineno))
                continue
            cast = None
            if tokens[0] in ('saturated', 'truncated'):
                cast, tokens = tokens[0], tokens[1:]
            if not tokens:
                raise DsdlError('missing field type', path, lineno)
            ftype = self._type(tokens[0], cast, ns, path, lineno)
            if ftype.category == 'void':
                if len(tokens) != 1:
                    raise DsdlError('void fields have no name', path, lineno)
                part.fields.append(Field(ftype, None, lineno))
                continue
            if len(tokens) != 2:
                raise DsdlError('field must be "[cast] type name"', path, lineno)
            fname = tokens[1]
            if not NAME_RE.match(fname):
                raise DsdlError('invalid field name %r' % fname, path, lineno)
            if fname in names:
                raise DsdlError('duplicate attribute name %s' % fname, path, lineno)
            names.add(fname)
            part.fields.append(Field(ftype, fname, lineno))
        for _, p in t.parts():
            if p.union:
                if len(p.fields) < 2:
                    raise DsdlError('a union needs at least two fields', path)
                if any(f.type.category == 'void' for f in p.fields):
                    raise DsdlError('a union cannot contain void fields', path)
        return t


def load(roots):
    """Parse and validate every definition under the given root namespace directories."""
    ns = Namespace()
    for r in roots:
        ns.add_root(r)
    return ns.parse_all()
