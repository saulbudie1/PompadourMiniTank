"""Files on the PC: settings, the repo and its ELF, the programmer.

elf_status(), find_programmer() and git() are copied from bench GUI v2
(bench/gui-v2-free, benchlib/store.py); elf_status() also reports "dirty".
Settings are new and live in ~/.bench3.json.
"""
import datetime
import glob
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

SETTINGS_FILE = Path.home() / ".bench3.json"
ELF_REL = Path("darkstd") / "Debug" / "darkstd.elf"
DEFAULTS = {
	"out_root": str(Path(os.environ.get("USERPROFILE") or Path.home()) / "bench3_runs"),
	"font_scale": 1.0,
	"rate_cap_hz": 500,
	"theme": "light",
	"elf": "",
}


def load_settings():
	s = dict(DEFAULTS)
	try:
		s.update(json.loads(SETTINGS_FILE.read_text()))
	except Exception:
		pass
	return s


def save_settings(s, keep=()):
	"""Write the settings. keep: keys left exactly as they are in the file (a demo run passes ("out_root",):
	it never sets or changes the real output root, not even to the default)."""
	out = dict(s)
	if keep:
		try:
			disk = json.loads(SETTINGS_FILE.read_text())
		except Exception:
			disk = {}
		for k in keep:
			if k in disk:
				out[k] = disk[k]
			else:
				out.pop(k, None)
	try:
		SETTINGS_FILE.write_text(json.dumps(out, indent=2))
	except OSError:
		pass


def demo_out_root():
	"""Where --demo keeps its History: the temp folder, never the real output root."""
	return Path(tempfile.gettempdir()) / "bench3_demo_runs"


def _same_dir(a, b):
	try:
		return os.path.normcase(os.path.abspath(str(a))) == os.path.normcase(os.path.abspath(str(b)))
	except Exception:
		return False


def out_root(settings, demo=False, out=None):
	"""-> (output root for this run, note or ""). A real run: --out, else Settings. A demo run never writes to the
	real output root (Settings' out_root or the default): --out when it is somewhere else, else demo_out_root()."""
	real = settings.get("out_root") or DEFAULTS["out_root"]
	if not demo:
		return Path(out or real), ""
	if out and not _same_dir(out, real) and not _same_dir(out, DEFAULTS["out_root"]):
		return Path(out), ""
	note = "demo: History in %s (never the real output root)" % demo_out_root()
	if out:
		note += "; --out %s is the real one, not used" % out
	return demo_out_root(), note


def git(repo, *a):
	try:
		return subprocess.run(["git", "-C", str(repo)] + list(a), capture_output=True,
			text=True, timeout=20).stdout.strip()
	except Exception as e:
		return "(git failed: %s)" % e


def repo_of(elf_path):
	"""The git checkout an ELF was built in (…/darkstd/Debug/darkstd.elf -> …)."""
	p = Path(elf_path).resolve()
	top = git(p.parent, "rev-parse", "--show-toplevel")
	return Path(top) if top and not top.startswith("(git") else p.parents[2]


def default_elf():
	"""<this checkout>/darkstd/Debug/darkstd.elf, or the main checkout's when this is a worktree."""
	here = Path(__file__).resolve().parents[3]
	cands = [here / ELF_REL]
	common = git(here, "rev-parse", "--path-format=absolute", "--git-common-dir")
	if common and not common.startswith("(git"):
		cands.append(Path(common).parent / ELF_REL)
	for c in cands:
		if c.is_file():
			return c
	return cands[0]


def sha256(path):
	h = hashlib.sha256()
	with open(path, "rb") as f:
		for chunk in iter(lambda: f.read(1 << 20), b""):
			h.update(chunk)
	return h.hexdigest()


def elf_hash(path):
	"""The 16-hex ELF hash every History event carries ("" if the file can't be read)."""
	try:
		return sha256(path)[:16]
	except OSError:
		return ""


def file_sig(path):
	"""(mtime_ns, size) or None: a cheap look at the ELF before hashing it."""
	try:
		st = os.stat(str(path))
		return st.st_mtime_ns, st.st_size
	except OSError:
		return None


class ElfWatch:
	"""When to re-read the build macros besides Flash ELF: the ELF's hash changed (a rebuild in CubeIDE).
	poll(now) looks at size + mtime (cheap); once a change has stood still for settle_s (CubeIDE may still be
	writing), it hashes the file and returns the new hash if it differs from the one the macros came from."""

	def __init__(self, path, hash_, settle_s=1.0):
		self.path, self.hash, self.settle_s = Path(path), hash_ or "", settle_s
		self.sig, self.changed_at = file_sig(self.path), None

	def poll(self, now):
		sig = file_sig(self.path)
		if sig != self.sig:
			self.sig, self.changed_at = sig, now
			return None
		if self.changed_at is None or now - self.changed_at < self.settle_s or sig is None:
			return None
		self.changed_at = None
		h = elf_hash(self.path)
		if h and h != self.hash:
			self.hash = h
			return h
		return None

	def mark(self, hash_):
		"""The macros were just read from the ELF with this hash (Flash ELF or a poll() hit)."""
		self.hash, self.sig, self.changed_at = hash_ or "", file_sig(self.path), None


def elf_status(elf):
	"""(problem or None, info dict) for an ELF in a checkout: build time, git head, dirty, stale."""
	elf = Path(elf)
	if not elf.is_file():
		return "no ELF at %s: build in CubeIDE first (Project > Build Project)" % elf, {}
	repo = repo_of(elf)
	mt = elf.stat().st_mtime
	newest, newest_f = 0, None
	for pat in ("darkstd/Core/**/*.c", "darkstd/Core/**/*.h"):
		for p in glob.glob(str(repo / pat), recursive=True):
			try:
				m = os.stat(p).st_mtime
			except OSError:
				continue
			if m > newest:
				newest, newest_f = m, p
	info = {"elf": str(elf), "repo": str(repo),
		"built": datetime.datetime.fromtimestamp(mt).isoformat(sep=" ", timespec="seconds"),
		"head": git(repo, "rev-parse", "--short", "HEAD"),
		"branch": git(repo, "rev-parse", "--abbrev-ref", "HEAD"),
		"dirty": bool(git(repo, "status", "--porcelain", "--", "darkstd")),
		"sha256": elf_hash(elf)}
	if newest > mt + 1:
		info["stale"] = os.path.relpath(newest_f, repo)
		return "ELF older than the source (%s) - rebuild?" % info["stale"], info
	return None, info


def find_programmer():
	cands = []
	w = shutil.which("STM32_Programmer_CLI")
	if w:
		cands.append(w)
	pats = [
		"C:/ST/STM32CubeIDE*/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI.exe",
		"C:/ST/STM32CubeIDE*/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI.exe",
		os.path.expandvars("%ProgramFiles%/STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe"),
		os.path.expandvars("%LOCALAPPDATA%/Programs/STM32CubeIDE*/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI.exe"),
	]
	for p in pats:
		cands += sorted(glob.glob(p))
	return cands[-1] if cands else None


def flash(elf):
	"""Program the ELF with STM32_Programmer_CLI (the ST-Link must be free). -> (ok, log text)"""
	cli = find_programmer()
	if not cli:
		return False, "STM32_Programmer_CLI not found (comes with CubeIDE / CubeProgrammer). Flash from CubeIDE."
	try:
		r = subprocess.run([cli, "-c", "port=SWD", "-w", str(elf), "-v", "-rst"],
			capture_output=True, text=True, timeout=180)
	except Exception as e:
		return False, "programmer failed: %s" % e
	log = (r.stdout or "") + (r.stderr or "")
	return r.returncode == 0, log[-3000:]
