#!/usr/bin/env python3
"""Check that every shared struct/union has one layout across the firmware.

A struct declared in a header must have the same size and member offsets in
every object file that uses it. A leaked `#pragma pack` (or a missing one)
gives the same type two layouts, and the compiler can't see it: each file is
consistent with itself. This reads the DWARF of every .o under the build
folder and compares.

Run
	python3 tools/check_struct_layout.py darkstd/build/ci
	python3 tools/check_struct_layout.py --dump darkstd/build/ci > layouts.txt

Checks structs and unions declared in headers (.h), by name: the struct tag,
or the typedef name for an anonymous one. Types declared in a .c file are
local to that file and skipped, since two files may use the same name for
different types. Objects under Drivers/ and Middlewares/ are skipped.
--dump prints every layout found (one line per type and layout), for diffing
two builds.

Blind spot: DWARF doesn't record alignment, so a pack that changes only a
struct's alignment (all members already at their natural offsets, no tail
padding) looks the same in both files.

Needs pyelftools (pip install pyelftools, or apt python3-pyelftools).
Exit: 0 if every type has one layout, 1 if any has more, 2 on usage error or
if no object file or no debug info was found (wrong folder, or built without
-g).
"""

import os
import sys
from collections import defaultdict

from elftools.elf.elffile import ELFFile

SKIP_DIRS = ("Drivers", "Middlewares")
AGGREGATES = ("DW_TAG_structure_type", "DW_TAG_union_type")


def attr(die, name):
	a = die.attributes.get(name)
	return a.value if a is not None else None


def text(value):
	return value.decode("utf-8", "replace") if isinstance(value, bytes) else value


def strip_typedefs(die):
	"""Follow typedef/const/volatile to the underlying type DIE."""
	while die is not None and die.tag in ("DW_TAG_typedef", "DW_TAG_const_type", "DW_TAG_volatile_type"):
		if "DW_AT_type" not in die.attributes:
			return None
		die = die.get_DIE_from_attribute("DW_AT_type")
	return die


def type_size(die):
	die = strip_typedefs(die)
	if die is None:
		return None
	if die.tag == "DW_TAG_array_type":
		# size of one element times the counts, enough to spot a change
		elem = type_size(die.get_DIE_from_attribute("DW_AT_type"))
		count = 1
		for sub in die.iter_children():
			if sub.tag == "DW_TAG_subrange_type":
				ub = attr(sub, "DW_AT_upper_bound")
				n = attr(sub, "DW_AT_count")
				count *= n if n is not None else (ub + 1 if isinstance(ub, int) else 0)
		return None if elem is None else elem * count
	return attr(die, "DW_AT_byte_size")


def member_offset(die):
	loc = attr(die, "DW_AT_data_member_location")
	if isinstance(loc, int) or loc is None:
		return loc or 0
	# DWARF 2/3 style: DW_OP_plus_uconst <uleb128>
	if len(loc) >= 2 and loc[0] == 0x23:
		val, shift = 0, 0
		for b in loc[1:]:
			val |= (b & 0x7F) << shift
			shift += 7
			if not b & 0x80:
				break
		return val
	return repr(loc)


def layout(die, prefix=""):
	"""Members as (name, byte offset, bit offset, bit size, size); anonymous
	struct/union members are expanded in place, with their own offsets."""
	out = []
	for m in die.iter_children():
		if m.tag != "DW_TAG_member":
			continue
		name = prefix + (text(attr(m, "DW_AT_name")) or "<anon>")
		off = member_offset(m)
		bits = (attr(m, "DW_AT_data_bit_offset"), attr(m, "DW_AT_bit_size"))
		mtype = m.get_DIE_from_attribute("DW_AT_type") if "DW_AT_type" in m.attributes else None
		out.append((name, off, bits[0], bits[1], type_size(mtype) if mtype is not None else None))
		inner = strip_typedefs(mtype) if mtype is not None else None
		if inner is not None and inner.tag in AGGREGATES and attr(inner, "DW_AT_name") is None:
			out.extend(layout(inner, name + "."))
	return tuple(out)


def file_name(lineprog, index):
	if index is None or lineprog is None:
		return None
	entries = lineprog["file_entry"]
	# file indices start at 0 in a version 5 line table, at 1 before that;
	# the line table can be older than the CU (GCC 13 + gas: CU 5, lines 3)
	i = index if lineprog.header["version"] >= 5 else index - 1
	if not 0 <= i < len(entries):
		return None
	return text(entries[i].name)


def scan_object(path, found):
	with open(path, "rb") as f:
		elf = ELFFile(f)
		if not elf.has_dwarf_info():
			return
		dwarf = elf.get_dwarf_info()
		for cu in dwarf.iter_CUs():
			lineprog = dwarf.line_program_for_CU(cu)
			typedef_names = defaultdict(set)
			for die in cu.iter_DIEs():
				if die.tag == "DW_TAG_typedef" and "DW_AT_type" in die.attributes:
					target = die.get_DIE_from_attribute("DW_AT_type")
					typedef_names[target.offset].add(text(attr(die, "DW_AT_name")))
			for die in cu.iter_DIEs():
				if die.tag not in AGGREGATES or attr(die, "DW_AT_declaration"):
					continue
				size = attr(die, "DW_AT_byte_size")
				if size is None:
					continue
				decl = file_name(lineprog, attr(die, "DW_AT_decl_file"))
				if decl is None or not decl.endswith(".h"):
					continue
				kind = "union" if die.tag == "DW_TAG_union_type" else "struct"
				tag = text(attr(die, "DW_AT_name"))
				names = {kind + " " + tag} if tag else set(typedef_names.get(die.offset, ()))
				for name in names:
					key = (name, os.path.basename(decl))
					found[key][(size, layout(die))].add(path)


def object_files(root):
	for dirpath, dirnames, filenames in os.walk(root):
		dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
		for fn in sorted(filenames):
			if fn.endswith(".o"):
				yield os.path.join(dirpath, fn)


def describe(lay):
	size, members = lay
	parts = []
	for name, off, bitoff, bitsize, msize in members:
		s = "%s@%s" % (name, off)
		if bitsize is not None:
			s += ":%s+%s" % (bitoff, bitsize)
		parts.append(s)
	return "%d B {%s}" % (size, ", ".join(parts))


def main(argv):
	args = [a for a in argv if a != "--dump"]
	dump = len(args) != len(argv)
	if len(args) != 1 or not os.path.isdir(args[0]):
		print("usage: check_struct_layout.py [--dump] BUILD_DIR", file=sys.stderr)
		return 2
	root = args[0]

	found = defaultdict(lambda: defaultdict(set))
	nobj = 0
	for path in object_files(root):
		scan_object(path, found)
		nobj += 1

	rel = lambda p: os.path.relpath(p, root).replace(os.sep, "/")
	if dump:
		for (name, header), lays in sorted(found.items()):
			for lay in sorted(lays, key=repr):
				print("%s (%s): %s" % (name, header, describe(lay)))

	bad = {k: v for k, v in found.items() if len(v) > 1}
	for (name, header), lays in sorted(bad.items()):
		print("MISMATCH %s (%s): %d layouts" % (name, header, len(lays)), file=sys.stderr)
		for lay, paths in sorted(lays.items(), key=lambda kv: kv[0][0]):
			print("  %s" % describe(lay), file=sys.stderr)
			print("    in %s" % ", ".join(sorted(rel(p) for p in paths)), file=sys.stderr)
	print("%d objects, %d shared types, %d with more than one layout"
		% (nobj, len(found), len(bad)), file=sys.stderr)
	if not found:
		print("error: no struct layouts found under %s (no .o files, or no -g)" % root, file=sys.stderr)
		return 2
	return 1 if bad else 0


if __name__ == "__main__":
	sys.exit(main(sys.argv[1:]))
