"""Old name for the test bench window (tools/test_bench.py); kept so radio_lab.bat still works."""
import runpy
from pathlib import Path

if __name__ == "__main__":
    runpy.run_path(str(Path(__file__).with_name("test_bench.py")), run_name="__main__")
