"""Двойной щелчок открывает окно; также поддерживаются аргументы командной строки."""
import sys
from dtwin.cli import main
from dtwin.config import ROOT
if __name__=='__main__':raise SystemExit(main(sys.argv[1:] or ['replay', str(ROOT/'results'/'reference')]))
