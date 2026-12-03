r"""Bench GUI v3: Tune, eight tests, History. Tools only; works with the normal main build.

    py tools\bench3\bench3.py            (ST-Link, reads darkstd/Debug/darkstd.elf)
    py tools\bench3\bench3.py --demo     (fake board, no hardware)
    py tools\bench3\bench3.py --elf path\to\darkstd.elf

The remote's right switch is the stop.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument("--demo", action="store_true", help="fake board with simulated loops and a remote panel")
	ap.add_argument("--elf", help="ELF to read (default: this checkout's darkstd/Debug/darkstd.elf)")
	ap.add_argument("--no-elf", action="store_true", help="with --demo: ignore the ELF, take the build config from "
		"this checkout's robot_config headers")
	ap.add_argument("--out", help="output root for this run (default: Settings, %%USERPROFILE%%\\bench3_runs; with "
		"--demo: %%TEMP%%\\bench3_demo_runs - a demo run never writes to or sets the real output root)")
	args = ap.parse_args()
	import tkinter as tk
	from benchlib.app import App
	root = tk.Tk()
	root.geometry("1400x900")
	App(root, args)
	root.mainloop()


if __name__ == "__main__":
	main()
