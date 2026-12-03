"""DWARF reader: find firmware variables in the ELF, and the #defines of a -g3 build.

Copied from bench GUI v2 (bench/gui-v2-free, benchlib/symbols.py) and trimmed:
the variable lookup is unchanged; Symbols.leaf() is new; the v2 capability and
badge helpers are gone and the macro reader returns every #define with its body.
"""
import os
import re
import struct

ATE_BOOL, ATE_FLOAT, ATE_SIGNED, ATE_SCHAR, ATE_UNSIGNED, ATE_UCHAR = 2, 4, 5, 6, 7, 8
QUALIFIERS = ("DW_TAG_const_type", "DW_TAG_volatile_type", "DW_TAG_restrict_type",
	"DW_TAG_atomic_type")


class Leaf:
	__slots__ = ("path", "off", "size", "kind", "lsb", "bits")

	def __init__(self, path, off, size, kind, lsb=None, bits=None):
		self.path, self.off, self.size, self.kind = path, off, size, kind
		self.lsb, self.bits = lsb, bits

	def decode(self, buf, base):
		raw = bytes(buf[self.off - base:self.off - base + self.size])
		if self.kind == "s":
			return raw.split(b"\0", 1)[0].decode("ascii", "replace")
		if self.kind == "f":
			return struct.unpack("<f" if self.size == 4 else "<d", raw)[0]
		v = int.from_bytes(raw, "little", signed=(self.kind == "i" and self.bits is None))
		if self.bits is not None:
			v = (v >> self.lsb) & ((1 << self.bits) - 1)
		return v


class Var:
	def __init__(self, name, cu, addr, tdie):
		self.name, self.cu, self.addr, self.tdie = name, cu, addr, tdie


class SymbolError(Exception):
	pass


def _attr(die, name):
	a = die.attributes.get(name)
	return None if a is None else a.value


def _type_of(die):
	if "DW_AT_type" not in die.attributes:
		return None
	return die.get_DIE_from_attribute("DW_AT_type")


def _strip(t, keep_typedef=False):
	while t is not None and (t.tag in QUALIFIERS or (t.tag == "DW_TAG_typedef" and not keep_typedef)):
		t = _type_of(t)
	return t


def _uleb(data, i):
	result = shift = 0
	while True:
		b = data[i]
		i += 1
		result |= (b & 0x7F) << shift
		shift += 7
		if not b & 0x80:
			return result, i


def _member_offset(m):
	a = m.attributes.get("DW_AT_data_member_location")
	if a is None:
		return 0
	if isinstance(a.value, int):
		return a.value
	data = list(a.value)
	if data and data[0] == 0x23:  # DW_OP_plus_uconst
		return _uleb(data, 1)[0]
	raise SymbolError("unsupported member location %r" % data)


def _array_dims(t):
	dims = []
	for c in t.iter_children():
		if c.tag != "DW_TAG_subrange_type":
			continue
		if "DW_AT_count" in c.attributes:
			dims.append(_attr(c, "DW_AT_count"))
		elif "DW_AT_upper_bound" in c.attributes:
			dims.append(_attr(c, "DW_AT_upper_bound") + 1)
		else:
			dims.append(0)
	return dims


def _byte_size(t):
	t = _strip(t)
	if t is None:
		return 0
	if "DW_AT_byte_size" in t.attributes:
		return _attr(t, "DW_AT_byte_size")
	if t.tag == "DW_TAG_array_type":
		n = 1
		for d in _array_dims(t):
			n *= d
		return n * _byte_size(_type_of(t))
	if t.tag == "DW_TAG_pointer_type":
		return 4
	return 0


def _is_char(t):
	t = _strip(t, keep_typedef=True)  # strip const/volatile only
	return (t is not None and t.tag == "DW_TAG_base_type"
		and _attr(t, "DW_AT_name") in (b"char",) and _attr(t, "DW_AT_byte_size") == 1)


def _scalar_kind(t):
	t = _strip(t)
	if t is None:
		return None, 0
	size = _byte_size(t)
	if t.tag == "DW_TAG_base_type":
		enc = _attr(t, "DW_AT_encoding")
		if enc == ATE_FLOAT:
			return "f", size
		if enc in (ATE_SIGNED, ATE_SCHAR):
			return "i", size
		return "u", size
	if t.tag == "DW_TAG_enumeration_type":
		under = _type_of(t)
		if under is not None:
			return _scalar_kind(under)[0], size
		return "u", size
	if t.tag == "DW_TAG_pointer_type":
		return "u", 4
	return None, size


class Symbols:
	def __init__(self, elf_path):
		from elftools.elf.elffile import ELFFile
		self.path = str(elf_path)
		self._f = open(elf_path, "rb")
		self.elf = ELFFile(self._f)
		if not self.elf.has_dwarf_info():
			raise SymbolError("%s has no debug info (build the Debug configuration)" % elf_path)
		self.vars = {}  # name -> [Var]
		dw = self.elf.get_dwarf_info()
		for cu in dw.iter_CUs():
			top = cu.get_top_DIE()
			cuname = os.path.basename((_attr(top, "DW_AT_name") or b"?").decode(errors="replace"))
			for die in top.iter_children():
				if die.tag != "DW_TAG_variable":
					continue
				loc = die.attributes.get("DW_AT_location")
				if loc is None or isinstance(loc.value, int):
					continue
				data = list(loc.value)
				if len(data) != 5 or data[0] != 0x03:  # DW_OP_addr <4 bytes>
					continue
				addr = int.from_bytes(bytes(data[1:5]), "little")
				src = die
				if "DW_AT_specification" in die.attributes:
					src = die.get_DIE_from_attribute("DW_AT_specification")
				name = _attr(die, "DW_AT_name") or _attr(src, "DW_AT_name")
				tdie = _type_of(die) or _type_of(src)
				if name is None or tdie is None:
					continue
				name = name.decode(errors="replace")
				self.vars.setdefault(name, []).append(Var(name, cuname, addr, tdie))

	def close(self):
		self._f.close()

	def var(self, name, cu=None):
		cands = self.vars.get(name, [])
		if cu is not None:
			cands = [v for v in cands if v.cu == cu]
		# the same object can be described by more than one CU; dedupe by address
		by_addr = {}
		for v in cands:
			by_addr.setdefault(v.addr, v)
		cands = list(by_addr.values())
		if not cands:
			raise SymbolError("no variable '%s'%s in this ELF" % (name, " in " + cu if cu else ""))
		if len(cands) > 1:
			raise SymbolError("'%s' is ambiguous: use one of %s" % (
				name, ", ".join("%s::%s" % (v.cu, name) for v in cands)))
		return cands[0]

	_tok = re.compile(r"\s*(?:\.([A-Za-z_]\w*)|\[(\d+)\])")

	def resolve(self, expr):
		"""expr -> (Var, byte offset from var start, type DIE, canonical path)"""
		e = expr.strip()
		cu = None
		m = re.match(r"^'?([\w.\-]+\.c)'?::", e)
		if m:
			cu, e = m.group(1), e[m.end():]
		m = re.match(r"^([A-Za-z_]\w*)", e)
		if not m:
			raise SymbolError("can't parse '%s'" % expr)
		v = self.var(m.group(1), cu)
		path = ("%s::%s" % (cu, v.name)) if cu else v.name
		off, t, rest = 0, v.tdie, e[m.end():]
		while rest.strip():
			m = self._tok.match(rest)
			if not m:
				raise SymbolError("can't parse '%s' near '%s'" % (expr, rest))
			rest = rest[m.end():]
			st = _strip(t)
			if m.group(1) is not None:
				if st is None or st.tag not in ("DW_TAG_structure_type", "DW_TAG_union_type"):
					raise SymbolError("'%s': %s is not a struct" % (expr, path))
				for c in st.iter_children():
					if c.tag == "DW_TAG_member" and _attr(c, "DW_AT_name") == m.group(1).encode():
						if "DW_AT_bit_size" in c.attributes:
							raise SymbolError("'%s': select the struct, not a bitfield member" % expr)
						off += _member_offset(c)
						t = _type_of(c)
						path += "." + m.group(1)
						break
				else:
					raise SymbolError("'%s': no member '%s'" % (expr, m.group(1)))
			else:
				if st is None or st.tag != "DW_TAG_array_type":
					raise SymbolError("'%s': %s is not an array" % (expr, path))
				dims = _array_dims(st)
				i = int(m.group(2))
				if dims and dims[0] and i >= dims[0]:
					raise SymbolError("'%s': index %d out of range (%d)" % (expr, i, dims[0]))
				inner = 1
				for d in dims[1:]:
					inner *= d
				esz = _byte_size(_type_of(st)) * inner
				off += i * esz
				path += "[%d]" % i
				if len(dims) > 1:
					raise SymbolError("'%s': multi-dimensional arrays not supported" % expr)
				t = _type_of(st)
		return v, off, t, path

	def leaves(self, t, path, off, out, limit=600):
		if len(out) >= limit:
			return out
		st = _strip(t)
		if st is None:
			return out
		if st.tag in ("DW_TAG_structure_type", "DW_TAG_union_type"):
			for c in st.iter_children():
				if c.tag != "DW_TAG_member":
					continue
				name = (_attr(c, "DW_AT_name") or b"?").decode(errors="replace")
				ct = _type_of(c)
				if "DW_AT_bit_size" in c.attributes:
					bits = _attr(c, "DW_AT_bit_size")
					kind, csize = _scalar_kind(ct)
					if "DW_AT_data_bit_offset" in c.attributes:
						dbo = _attr(c, "DW_AT_data_bit_offset")
						boff, lsb = dbo // 8, dbo % 8
						size = (lsb + bits + 7) // 8
					else:
						boff = _member_offset(c)
						size = _attr(c, "DW_AT_byte_size") or csize
						lsb = size * 8 - _attr(c, "DW_AT_bit_offset") - bits
					out.append(Leaf(path + "." + name, off + boff, size, kind or "u", lsb, bits))
				else:
					self.leaves(ct, path + "." + name, off + _member_offset(c), out, limit)
			return out
		if st.tag == "DW_TAG_array_type":
			et = _type_of(st)
			dims = _array_dims(st)
			if _is_char(et) and len(dims) == 1:
				out.append(Leaf(path, off, dims[0], "s"))
				return out
			n = 1
			for d in dims:
				n *= d
			esz = _byte_size(et)
			for i in range(n):
				self.leaves(et, "%s[%d]" % (path, i), off + i * esz, out, limit)
			return out
		kind, size = _scalar_kind(st)
		if kind is not None and size:
			out.append(Leaf(path, off, size, kind))
		return out

	def leaf(self, expr):
		"""expr -> one scalar Leaf with an absolute address (SymbolError if not a scalar)."""
		v, off, t, path = self.resolve(expr)
		kind, size = _scalar_kind(t)
		if kind is None or not size:
			raise SymbolError("'%s' is not a number" % expr)
		return Leaf(path, v.addr + off, size, kind)

	def expand(self, expr):
		"""expr -> (Var, [Leaf]) with Leaf.off as an absolute address"""
		v, off, t, path = self.resolve(expr)
		leaves = self.leaves(t, path, v.addr + off, [])
		if not leaves:
			raise SymbolError("'%s' has no readable fields" % expr)
		return v, leaves


# ---------------------------------------------------------------------------
# #defines (gcc -g3 puts them in .debug_macro / .debug_str)
# ---------------------------------------------------------------------------
# "NAME VALUE", NUL-terminated: how gcc stores an object-like #define. Function-like
# macros ("NAME(x) ...") and #undefs ("NAME") don't match.
_MACRO_RE = re.compile(rb"([A-Za-z_][A-Za-z0-9_]*) ([^\x00]*)\x00")


def all_macros(elf):
	"""{name: [distinct bodies]} for every object-like #define in the build, or None when
	the ELF has no macro info (not a -g3 build). The scan takes a 'NAME body' string that
	starts right after a NUL or other non-text byte, so it can pick up a few non-macro
	strings from .debug_str ("long unsigned int" -> long); look names up, don't list them.
	Only #defines the preprocessor actually took are recorded, so an #ifdef'd-out one is
	absent and a commented-out one (//#define X) is absent."""
	macro = elf.get_section_by_name(".debug_macro") or elf.get_section_by_name(".debug_macinfo")
	if macro is None:
		return None
	out = {}
	for sec in (macro, elf.get_section_by_name(".debug_str")):
		if sec is None:
			continue
		data = sec.data()
		for m in _MACRO_RE.finditer(data):
			s = m.start(1)
			if s and 0x20 <= data[s - 1] < 0x7F:
				continue
			name = m.group(1).decode("ascii", "replace")
			body = m.group(2).decode("ascii", "replace").strip()
			vals = out.setdefault(name, [])
			if body not in vals:
				vals.append(body)
	return out


def has_expr(syms, expr):
	"""True if expr ('a.b[2]', 'file.c::x') resolves in this ELF."""
	try:
		syms.resolve(expr)
		return True
	except SymbolError:
		return False
