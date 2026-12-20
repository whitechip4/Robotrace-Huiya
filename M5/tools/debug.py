"""Run the standalone host tool from Windows, WSL, or Linux."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from m5debug.cli import main

if __name__ == '__main__':
    main()
