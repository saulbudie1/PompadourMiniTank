"""When the gains on the board become the baseline (the values Revert writes back).

After a reset (Flash ELF, the reset button, SHIFT+CTRL held with the right switch UP) the PID
structs read 0 until each task's init has run. A baseline read then makes Revert write zeros.
So a loop's baseline is taken only once its gains have been unchanged for BASELINE_STABLE_S and
are not all zero, or have stayed all zero with the board up for BASELINE_ZERO_OK_S (the build
really has them at zero).

A reset (uwTick goes backwards, or is well behind where it should be after a reconnect) drops
every baseline and starts over; so does Flash ELF. A reconnect without a reset keeps them, so
Revert still goes back to the firmware's own values after you've written gains.

A loop's rows are its fields: the five gains of a PID loop, or the variables of a loop that is not a PID (spin:
g_spin_rate_max). A loop with no writable row (spin on a build without S1) has no baseline to take.
"""
import thresholds as th

from . import fw


class Baseline:
	def __init__(self, loops):
		self.loops = loops                    # {key: fw.Loop}
		self.values = {}                      # "loop.field" -> [value per instance]; only settled loops
		self.pending = self._tracked()
		self.reason = "connect"
		self._cand = {}                       # loop -> (snapshot, wall time it was first seen)
		self._tick = None                     # (uwTick, wall time) of the last sample

	def _tracked(self):
		return {k for k, lp in self.loops.items() if lp.fields}

	def exprs(self):
		return [e for k in sorted(self.pending) for f in self.loops[k].fields for e in self.loops[k].exprs(f)]

	def restart(self, reason):
		self.values.clear()
		self._cand.clear()
		self.pending = self._tracked()
		self.reason = reason

	def _snapshot(self, k, vals):
		return tuple(tuple(vals.get(e) for e in self.loops[k].exprs(f)) for f in self.loops[k].fields)

	def feed(self, t, vals):
		"""One sample. -> ("reset" or None, [loops whose baseline was just taken])."""
		event = None
		tick = vals.get(fw.HEADER["tick"])
		if tick is not None:
			if self._tick is not None:
				last, last_t = self._tick
				expected = last + (t - last_t) * 1000.0
				if tick < last or tick < expected - th.RESET_SLACK_MS:
					self.restart("reset")
					event = "reset"
			self._tick = (tick, t)
		settled = []
		for k in sorted(self.pending):
			snap = self._snapshot(k, vals)
			if any(v is None for row in snap for v in row):
				continue  # this sample didn't read the gains (sampler plan not updated yet)
			c = self._cand.get(k)
			if c is None or c[0] != snap:
				self._cand[k] = (snap, t)
				continue
			if t - c[1] < th.BASELINE_STABLE_S:
				continue
			zero = all(v == 0 for row in snap for v in row)
			if zero and (tick is None or tick < th.BASELINE_ZERO_OK_S * 1000):
				continue
			self._settle(k, snap)
			settled.append(k)
		return event, settled

	def _settle(self, k, snap):
		for f, row in zip(self.loops[k].fields, snap):
			self.values["%s.%s" % (k, f)] = list(row)
		self.pending.discard(k)
		self._cand.pop(k, None)

	def before_write(self, k):
		"""The window is about to write a gain of loop k. If its baseline is still pending, take the last
		stable non-zero reading now, before the write changes it. -> True if it was taken."""
		c = self._cand.get(k)
		if k in self.pending and c and not all(v == 0 for row in c[0] for v in row):
			self._settle(k, c[0])
			return True
		return False

	def loop_values(self, k):
		return {f: self.values.get("%s.%s" % (k, f)) for f in self.loops[k].fields}
